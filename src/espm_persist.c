/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Persistent Module Storage (NVS)
 *
 * Each module stored as NVS blob keyed by module name.
 * Index key "espm_idx" holds comma-separated list of module names.
 * Each module also stores core_id and timeout_ms as separate keys:
 *   "<name>_c" = core_id, "<name>_t" = timeout_ms
 */
#include "espm_persist.h"
#include "espm_registry.h"

#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static const char *TAG = "espm_nvs";

#define NVS_NAMESPACE   "espm"
#define NVS_INDEX_KEY   "espm_idx"
#define INDEX_BUF_SIZE  256   /* fits 8 modules * ~16 chars each */

/* Keys of the module blob and of its two meta values share one NVS namespace:
 *   "<name>"   blob          "<name13>_c"  core_id        "<name13>_t"  timeout_ms
 * where name13 is the first 13 characters of the name (15 is the NVS key limit). */
#define META_PREFIX_LEN 13

static nvs_handle_t      s_nvs;
static bool              s_inited;
static SemaphoreHandle_t s_lock;   /* index read-modify-write and save/delete */

/* ── Index helpers ──────────────────────────────────────── */

static espm_err_t read_index(char *buf, size_t buf_size)
{
    size_t len = buf_size;
    esp_err_t err = nvs_get_str(s_nvs, NVS_INDEX_KEY, buf, &len);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        buf[0] = '\0';
        return ESPM_OK;
    }
    if (err != ESP_OK) {
        return ESPM_ERR_PERSIST;
    }
    return ESPM_OK;
}

static espm_err_t write_index(const char *buf)
{
    esp_err_t err = nvs_set_str(s_nvs, NVS_INDEX_KEY, buf);
    if (err != ESP_OK) {
        return ESPM_ERR_PERSIST;
    }
    return nvs_commit(s_nvs) == ESP_OK ? ESPM_OK : ESPM_ERR_PERSIST;
}

static bool index_contains(const char *index, const char *name)
{
    const char *p = index;
    size_t nlen = strlen(name);

    while (*p) {
        if (strncmp(p, name, nlen) == 0 &&
            (p[nlen] == ',' || p[nlen] == '\0')) {
            return true;
        }
        const char *next = strchr(p, ',');
        if (!next) break;
        p = next + 1;
    }
    return false;
}

static espm_err_t index_add(const char *name)
{
    char buf[INDEX_BUF_SIZE];
    espm_err_t err = read_index(buf, sizeof(buf));
    if (err != ESPM_OK) return err;

    if (index_contains(buf, name)) {
        return ESPM_OK;
    }

    size_t cur_len = strlen(buf);
    size_t name_len = strlen(name);

    if (cur_len + name_len + 2 > sizeof(buf)) {
        return ESPM_ERR_PERSIST;
    }

    if (cur_len > 0) {
        buf[cur_len] = ',';
        cur_len++;
    }
    memcpy(buf + cur_len, name, name_len);
    buf[cur_len + name_len] = '\0';

    return write_index(buf);
}

static espm_err_t index_remove(const char *name)
{
    char buf[INDEX_BUF_SIZE];
    espm_err_t err = read_index(buf, sizeof(buf));
    if (err != ESPM_OK) return err;

    char out[INDEX_BUF_SIZE];
    out[0] = '\0';
    size_t out_len = 0;

    char *saveptr = NULL;
    char *token = strtok_r(buf, ",", &saveptr);

    while (token) {
        if (strcmp(token, name) != 0) {
            if (out_len > 0) {
                out[out_len++] = ',';
            }
            size_t tlen = strlen(token);
            memcpy(out + out_len, token, tlen);
            out_len += tlen;
        }
        token = strtok_r(NULL, ",", &saveptr);
    }
    out[out_len] = '\0';

    return write_index(out);
}

/* ── Meta key helpers ───────────────────────────────────── */

/* NVS keys are limited to 15 chars (NVS_KEY_NAME_MAX_SIZE - 1).
 * The meta key is the first META_PREFIX_LEN characters of the name plus "_c" or
 * "_t". Two names longer than META_PREFIX_LEN that share that prefix therefore
 * share their meta keys ("scanner_wifi_1" and "scanner_wifi_2"): save refuses
 * the second one, see name_collides(). */
static void meta_key_core(const char *name, char *key, size_t key_size)
{
    snprintf(key, key_size, "%.*s_c", META_PREFIX_LEN, name);
}

static void meta_key_timeout(const char *name, char *key, size_t key_size)
{
    snprintf(key, key_size, "%.*s_t", META_PREFIX_LEN, name);
}


/* A name that cannot be stored without damaging another key: it would be the
 * index key, a meta key of another module, or it would split the comma list. */
static bool name_is_storable(const char *name)
{
    size_t len = strlen(name);
    if (len == 0 || len >= ESPM_NAME_MAX)      return false;   /* NVS key limit */
    if (strchr(name, ','))                     return false;   /* index separator */
    if (strcmp(name, NVS_INDEX_KEY) == 0)      return false;
    if (len >= 2 && name[len - 2] == '_' &&
        (name[len - 1] == 'c' || name[len - 1] == 't')) return false;   /* meta key shape */
    return true;
}

/* True when another persisted module already owns the meta keys of `name`. */
static bool name_collides(const char *index, const char *name)
{
    size_t nlen = strlen(name);
    size_t nkey = nlen < META_PREFIX_LEN ? nlen : META_PREFIX_LEN;
    const char *p = index;

    while (*p) {
        size_t tlen = strcspn(p, ",");
        size_t tkey = tlen < META_PREFIX_LEN ? tlen : META_PREFIX_LEN;
        bool same = (tlen == nlen) && strncmp(p, name, tlen) == 0;
        if (!same && tkey == nkey && strncmp(p, name, nkey) == 0) {
            return true;
        }
        if (p[tlen] == '\0') break;
        p += tlen + 1;
    }
    return false;
}

/* ── Public API ─────────────────────────────────────────── */

espm_err_t espm_persist_init(void)
{
    if (s_inited) return ESPM_OK;

    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return ESPM_ERR_ALLOC;
    }

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &s_nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return ESPM_ERR_PERSIST;
    }

    s_inited = true;
    ESP_LOGI(TAG, "NVS persistence initialized");
    return ESPM_OK;
}

static espm_err_t persist_save_locked(const char *name, const void *data, size_t size,
                             int core_id, uint32_t timeout_ms)
{
    if (!s_inited || !name || !data || size == 0) {
        return ESPM_ERR_INVALID;
    }

    /*
     * Blobs must be stored in signed format: [32B HMAC][ELF].
     * The caller (mod_persist command) must pass the full signed blob,
     * not just the raw ELF - this allows autoload to re-verify with verify=true.
     */
    if (size <= ESPM_HMAC_LEN) {
        ESP_LOGE(TAG, "blob too small to be signed (%u bytes)", (unsigned)size);
        return ESPM_ERR_INVALID;
    }

    if (!name_is_storable(name)) {
        ESP_LOGE(TAG, "name '%s' cannot be stored", name);
        return ESPM_ERR_INVALID;
    }

    /* Everything the index can refuse is checked before the first write, so a
     * refused save leaves nothing behind in NVS. */
    char idx[INDEX_BUF_SIZE];
    espm_err_t ierr = read_index(idx, sizeof(idx));
    if (ierr != ESPM_OK) return ierr;
    bool was_present = index_contains(idx, name);
    if (name_collides(idx, name)) {
        ESP_LOGE(TAG, "'%s' shares its meta keys with another persisted module", name);
        return ESPM_ERR_INVALID;
    }
    if (!was_present &&
        strlen(idx) + strlen(name) + 2 > sizeof(idx)) {
        ESP_LOGE(TAG, "index full, cannot persist '%s'", name);
        return ESPM_ERR_PERSIST;
    }

    /* Write blob */
    esp_err_t err = nvs_set_blob(s_nvs, name, data, size);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_set_blob '%s' failed: %s", name, esp_err_to_name(err));
        return ESPM_ERR_PERSIST;
    }

    char key[ESPM_NAME_MAX];
    meta_key_core(name, key, sizeof(key));
    if (nvs_set_i32(s_nvs, key, core_id) != ESP_OK) {
        ESP_LOGW(TAG, "nvs_set_i32 core_id failed for '%s'", name);
    }

    /* Write timeout_ms */
    meta_key_timeout(name, key, sizeof(key));
    if (nvs_set_u32(s_nvs, key, timeout_ms) != ESP_OK) {
        ESP_LOGW(TAG, "nvs_set_u32 timeout_ms failed for '%s'", name);
    }

    err = nvs_commit(s_nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_commit failed: %s", esp_err_to_name(err));
        return ESPM_ERR_PERSIST;
    }

    /* Update index */
    espm_err_t ret = index_add(name);
    if (ret != ESPM_OK) {
        ESP_LOGE(TAG, "index update failed for '%s'", name);
        if (!was_present) {
            /* No index entry would ever reach these keys again. */
            nvs_erase_key(s_nvs, name);
            meta_key_core(name, key, sizeof(key));
            nvs_erase_key(s_nvs, key);
            meta_key_timeout(name, key, sizeof(key));
            nvs_erase_key(s_nvs, key);
            nvs_commit(s_nvs);
        }
        return ret;
    }

    ESP_LOGI(TAG, "saved '%s' (%u bytes)", name, (unsigned)size);
    return ESPM_OK;
}

espm_err_t espm_persist_save(const char *name, const void *data, size_t size,
                             int core_id, uint32_t timeout_ms)
{
    if (!s_inited || !name || !data || size == 0) {
        return ESPM_ERR_INVALID;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    espm_err_t ret = persist_save_locked(name, data, size, core_id, timeout_ms);
    xSemaphoreGive(s_lock);
    return ret;
}

static espm_err_t persist_delete_locked(const char *name)
{
    if (strcmp(name, NVS_INDEX_KEY) == 0) {
        return ESPM_ERR_INVALID;   /* would erase the index itself */
    }

    /* Erase blob */
    esp_err_t err = nvs_erase_key(s_nvs, name);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "nvs_erase_key '%s' failed: %s", name, esp_err_to_name(err));
    }

    /* Erase metadata, unless another persisted module owns the same keys */
    char key[ESPM_NAME_MAX];
    char idx[INDEX_BUF_SIZE];
    if (read_index(idx, sizeof(idx)) != ESPM_OK || !name_collides(idx, name)) {
        meta_key_core(name, key, sizeof(key));
        nvs_erase_key(s_nvs, key);
        meta_key_timeout(name, key, sizeof(key));
        nvs_erase_key(s_nvs, key);
    }

    err = nvs_commit(s_nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_commit after delete failed: %s", esp_err_to_name(err));
        return ESPM_ERR_PERSIST;
    }

    /* Update index */
    espm_err_t ret = index_remove(name);
    if (ret != ESPM_OK) {
        return ret;
    }

    ESP_LOGI(TAG, "deleted '%s'", name);
    return ESPM_OK;
}

espm_err_t espm_persist_delete(const char *name)
{
    if (!s_inited || !name) {
        return ESPM_ERR_INVALID;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    espm_err_t ret = persist_delete_locked(name);
    xSemaphoreGive(s_lock);
    return ret;
}

espm_err_t espm_persist_autoload(void)
{
    if (!s_inited) {
        return ESPM_ERR_INVALID;
    }

    char buf[INDEX_BUF_SIZE];
    if (read_index(buf, sizeof(buf)) != ESPM_OK) {
        return ESPM_ERR_PERSIST;
    }
    if (buf[0] == '\0') {
        ESP_LOGI(TAG, "no persisted modules to autoload");
        return ESPM_OK;
    }

    int loaded = 0;
    int failed = 0;
    char *saveptr = NULL;
    char *token = strtok_r(buf, ",", &saveptr);

    while (token) {
        /* Get blob size first */
        size_t blob_size = 0;
        esp_err_t err = nvs_get_blob(s_nvs, token, NULL, &blob_size);
        if (err != ESP_OK || blob_size == 0) {
            ESP_LOGW(TAG, "skip '%s': no blob found", token);
            failed++;
            token = strtok_r(NULL, ",", &saveptr);
            continue;
        }

        /* Allocate and read blob */
        void *data = malloc(blob_size);
        if (!data) {
            ESP_LOGE(TAG, "skip '%s': alloc failed (%u bytes)", token,
                     (unsigned)blob_size);
            failed++;
            token = strtok_r(NULL, ",", &saveptr);
            continue;
        }

        err = nvs_get_blob(s_nvs, token, data, &blob_size);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "skip '%s': read failed", token);
            free(data);
            failed++;
            token = strtok_r(NULL, ",", &saveptr);
            continue;
        }

        /* Read metadata */
        char key[ESPM_NAME_MAX];
        int32_t core_id = ESPM_CORE_ANY;
        meta_key_core(token, key, sizeof(key));
        nvs_get_i32(s_nvs, key, &core_id);

        uint32_t timeout = 0;
        meta_key_timeout(token, key, sizeof(key));
        nvs_get_u32(s_nvs, key, &timeout);

        /* Load via registry - always re-verify signature on autoload.
         * NVS could be tampered with physical flash access; verify=true
         * ensures only correctly-signed blobs execute. */
        espm_load_config_t cfg = ESPM_LOAD_CONFIG_DEFAULT();
        cfg.name       = token;
        cfg.data       = data;
        cfg.data_size  = blob_size;
        cfg.core_id    = core_id;
        cfg.timeout_ms = timeout;
        cfg.verify     = true;

        espm_err_t ret = espm_registry_load(&cfg);
        free(data);

        if (ret != ESPM_OK) {
            ESP_LOGE(TAG, "autoload '%s' failed: %d", token, ret);
            failed++;
        } else {
            ESP_LOGI(TAG, "autoloaded '%s'", token);
            loaded++;
        }

        token = strtok_r(NULL, ",", &saveptr);
    }

    ESP_LOGI(TAG, "autoload complete: %d loaded, %d failed", loaded, failed);
    return (failed > 0) ? ESPM_ERR_PERSIST : ESPM_OK;
}
