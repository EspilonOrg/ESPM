/* SPDX-License-Identifier: MIT */
/*
 * espilonRTOS - Offline Data Buffer
 *
 * FIFO ring buffer on SPIFFS. Each entry is a file:
 *   /spiffs/buf/<seq>.bin  →  [hdr: type(1) + ts_ms(8) + size(4)] + payload
 * Buffer state tracked in:
 *   /spiffs/buf/.meta      →  [head_seq(4) + tail_seq(4)]
 *
 * Eviction policy: oldest entry dropped when full (FIFO).
 * On flush: entries delivered via callback, then zero-overwritten and deleted.
 */
#include "espm_buffer.h"
#include "espm_store.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_spiffs.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

static const char *TAG = "espm_buf";

#define BUF_META_PATH  ESPM_STORE_BASE "/buf/.meta"
#define BUF_ENTRY_DIR  ESPM_STORE_BASE "/buf"
#define MAX_ENTRIES    CONFIG_ESPM_BUF_MAX_ENTRIES
#define MAX_PAYLOAD    CONFIG_ESPM_BUF_MAX_PAYLOAD

/* ── On-flash structures ─────────────────────────────────── */

typedef struct __attribute__((packed)) {
    uint32_t head_seq;
    uint32_t tail_seq;
} buf_meta_t;

typedef struct __attribute__((packed)) {
    uint8_t  type;
    uint64_t ts_ms;
    uint32_t size;
} buf_hdr_t;

static SemaphoreHandle_t s_mutex = NULL;

/* ── Internal helpers ────────────────────────────────────── */

static void entry_path(char *out, size_t n, uint32_t seq)
{
    /* Filename wraps at 1,000,000 - far beyond any practical entry count */
    snprintf(out, n, "%s/%06u.bin", BUF_ENTRY_DIR, (unsigned)(seq % 1000000u));
}

static void load_meta(buf_meta_t *m)
{
    FILE *f = fopen(BUF_META_PATH, "rb");
    if (!f) {
        m->head_seq = 0;
        m->tail_seq = 0;
        return;
    }
    if (fread(m, 1, sizeof(*m), f) != sizeof(*m)) {
        m->head_seq = 0;
        m->tail_seq = 0;
    }
    fclose(f);
}

static void save_meta(const buf_meta_t *m)
{
    FILE *f = fopen(BUF_META_PATH, "wb");
    if (!f) {
        ESP_LOGE(TAG, "meta save failed");
        return;
    }
    fwrite(m, 1, sizeof(*m), f);
    fclose(f);
}

void espm_buf_init(void)
{
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
    }
}

static bool ensure_mutex(void)
{
    return s_mutex != NULL;
}

/* Zero-overwrite + delete an entry file */
static void zero_delete(const char *path, size_t payload_size)
{
    FILE *f = fopen(path, "rb+");
    if (f) {
        uint8_t z[32];
        memset(z, 0, sizeof(z));
        size_t rem = sizeof(buf_hdr_t) + payload_size;
        while (rem > 0) {
            size_t c = (rem > sizeof(z)) ? sizeof(z) : rem;
            fwrite(z, 1, c, f);
            rem -= c;
        }
        fclose(f);
    }
    remove(path);
}

/* ── Public API ──────────────────────────────────────────── */

espm_err_t espm_buf_push(uint8_t type, const void *data, size_t len)
{
    if (!data || len == 0 || len > MAX_PAYLOAD)  return ESPM_ERR_INVALID;
    if (!espm_store_is_mounted())                return ESPM_ERR_INVALID;
    if (!ensure_mutex())                         return ESPM_ERR_ALLOC;

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    buf_meta_t m;
    load_meta(&m);

    /* Evict oldest entry if ring is full */
    uint32_t count = m.tail_seq - m.head_seq;
    if ((int32_t)count >= MAX_ENTRIES) {
        char old[72];
        entry_path(old, sizeof(old), m.head_seq);
        remove(old);   /* content already "used", no need to zero */
        m.head_seq++;
        ESP_LOGW(TAG, "full - evicted seq=%u", (unsigned)(m.head_seq - 1));
    }

    /* Write entry file */
    char path[72];
    entry_path(path, sizeof(path), m.tail_seq);

    FILE *f = fopen(path, "wb");
    if (!f) {
        xSemaphoreGive(s_mutex);
        ESP_LOGE(TAG, "open failed: %s", path);
        return ESPM_ERR_STORE;
    }

    buf_hdr_t hdr = {
        .type  = type,
        .ts_ms = (uint64_t)(esp_timer_get_time() / 1000),
        .size  = (uint32_t)len,
    };

    bool write_ok = (fwrite(&hdr, 1, sizeof(hdr), f) == sizeof(hdr)) &&
                    (fwrite(data, 1, len, f) == len);
    fclose(f);

    if (!write_ok) {
        remove(path);   /* remove partial file */
        xSemaphoreGive(s_mutex);
        ESP_LOGE(TAG, "write failed: %s", path);
        return ESPM_ERR_STORE;
    }

    m.tail_seq++;
    save_meta(&m);

    xSemaphoreGive(s_mutex);

    ESP_LOGD(TAG, "push type=0x%02x len=%u seq=%u",
             type, (unsigned)len, (unsigned)(m.tail_seq - 1));
    return ESPM_OK;
}

/* Record that every entry before new_head has been delivered or dropped.
 * The meta on flash is re-read here, never reused from before a callback:
 * entries pushed (and entries evicted by a push) while the mutex was released
 * are in it, and only head moves. Caller holds s_mutex. */
static void commit_head(uint32_t new_head)
{
    buf_meta_t m;
    load_meta(&m);
    if ((int32_t)(new_head - m.head_seq) > 0) {
        m.head_seq = new_head;
        save_meta(&m);
    }
}

espm_err_t espm_buf_flush(espm_buf_flush_fn fn, void *ctx)
{
    if (!fn)                          return ESPM_ERR_INVALID;
    if (!espm_store_is_mounted())     return ESPM_ERR_INVALID;
    if (!ensure_mutex())              return ESPM_ERR_ALLOC;

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    buf_meta_t m;
    load_meta(&m);

    uint32_t flushed = 0;

    /* The loop ends at the tail seen now; entries pushed during a callback are
     * delivered by the next flush. */
    for (uint32_t seq = m.head_seq; seq != m.tail_seq; seq++) {
        char path[72];
        entry_path(path, sizeof(path), seq);

        FILE *f = fopen(path, "rb");
        if (!f) {
            /* File missing - advance head and continue */
            commit_head(seq + 1);
            continue;
        }

        buf_hdr_t hdr;
        if (fread(&hdr, 1, sizeof(hdr), f) != sizeof(hdr) ||
            hdr.size == 0 || hdr.size > MAX_PAYLOAD) {
            fclose(f);
            remove(path);
            commit_head(seq + 1);
            continue;
        }

        void *payload = malloc(hdr.size);
        if (!payload) {
            /* OOM - stop flush, preserve remaining entries */
            fclose(f);
            ESP_LOGW(TAG, "OOM at seq=%u - %u entries remaining",
                     (unsigned)seq, (unsigned)(m.tail_seq - seq));
            break;
        }

        bool ok = (fread(payload, 1, hdr.size, f) == hdr.size);
        fclose(f);

        if (ok) {
            /* Release mutex before calling user callback - the callback
             * may call espm_buf_push() which would deadlock on the same
             * non-recursive mutex. */
            xSemaphoreGive(s_mutex);
            fn(hdr.type, hdr.ts_ms, payload, hdr.size, ctx);
            flushed++;
            xSemaphoreTake(s_mutex, portMAX_DELAY);
        }

        free(payload);
        zero_delete(path, hdr.size);
        commit_head(seq + 1);
    }

    xSemaphoreGive(s_mutex);

    if (flushed > 0) {
        ESP_LOGI(TAG, "flushed %u entries to C2", (unsigned)flushed);
    }
    return ESPM_OK;
}

uint32_t espm_buf_pending_count(void)
{
    if (!espm_store_is_mounted()) return 0;
    if (!ensure_mutex())         return 0;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    buf_meta_t m;
    load_meta(&m);
    uint32_t count = m.tail_seq - m.head_seq;
    xSemaphoreGive(s_mutex);
    return count;
}

size_t espm_buf_pending_bytes(void)
{
    if (!espm_store_is_mounted()) return 0;
    size_t total = 0, used = 0;
    esp_spiffs_info(ESPM_STORE_PARTITION, &total, &used);
    return used;
}

espm_err_t espm_buf_clear(void)
{
    if (!espm_store_is_mounted()) return ESPM_ERR_INVALID;
    if (!ensure_mutex())          return ESPM_ERR_ALLOC;

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    buf_meta_t m;
    load_meta(&m);

    for (uint32_t seq = m.head_seq; seq != m.tail_seq; seq++) {
        char path[72];
        entry_path(path, sizeof(path), seq);
        remove(path);
    }

    m.head_seq = 0;
    m.tail_seq = 0;
    save_meta(&m);

    xSemaphoreGive(s_mutex);
    ESP_LOGI(TAG, "buffer cleared");
    return ESPM_OK;
}
