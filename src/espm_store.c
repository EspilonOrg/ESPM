/* SPDX-License-Identifier: MIT */
/*
 * espilonRTOS - SPIFFS Persistent Store
 */
#include "espm_store.h"
#include "espm_buffer.h"
#include "esp_spiffs.h"
#include "esp_log.h"
#include "esp_random.h"

#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

static const char *TAG = "espm_store";

static bool s_mounted = false;

espm_err_t espm_store_init(void)
{
    if (s_mounted) return ESPM_OK;

    esp_vfs_spiffs_conf_t conf = {
        .base_path             = ESPM_STORE_BASE,
        .partition_label       = ESPM_STORE_PARTITION,
        .max_files             = CONFIG_ESPM_STORE_MAX_FILES,
        .format_if_mount_failed = true,
    };

    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "mount failed: %s", esp_err_to_name(ret));
        return ESPM_ERR_STORE;
    }

    s_mounted = true;

    size_t total = 0, used = 0;
    esp_spiffs_info(ESPM_STORE_PARTITION, &total, &used);
    ESP_LOGI(TAG, "mounted - %u / %u bytes used", (unsigned)used, (unsigned)total);

    /* Pre-create buffer mutex during single-threaded boot to avoid race */
    espm_buf_init();

    return ESPM_OK;
}

bool espm_store_is_mounted(void)
{
    return s_mounted;
}

size_t espm_store_free_bytes(void)
{
    if (!s_mounted) return 0;
    size_t total = 0, used = 0;
    esp_spiffs_info(ESPM_STORE_PARTITION, &total, &used);
    return (total > used) ? (total - used) : 0;
}

espm_err_t espm_store_wipe(void)
{
    if (!s_mounted) return ESPM_ERR_STORE;

    /*
     * Overwrite every file with random data before formatting.
     * This prevents trivial flash-dump recovery of cert/buffer content.
     * Note: flash wear-leveling copies may still exist - this is a
     * best-effort erasure for embedded contexts without secure erase HW.
     */
    DIR *dir = opendir(ESPM_STORE_BASE);
    if (dir) {
        struct dirent *ent;
        char path[280];   /* ESPM_STORE_BASE(7) + d_name(max 255) + NUL */
        uint8_t rnd[64];

        while ((ent = readdir(dir)) != NULL) {
            /* SPIFFS is flat: d_name is the whole file name ("certs/ca"), and the
             * VFS drops the leading '/' of a root listing. Join with exactly one
             * separator whichever form the VFS returns. */
            const char *leaf = ent->d_name;
            while (*leaf == '/') leaf++;
            snprintf(path, sizeof(path), "%s/%s", ESPM_STORE_BASE, leaf);

            FILE *f = fopen(path, "rb+");
            if (!f) continue;

            fseek(f, 0, SEEK_END);
            long fsize = ftell(f);
            rewind(f);

            while (fsize > 0) {
                int chunk = (fsize > (long)sizeof(rnd)) ? (int)sizeof(rnd) : (int)fsize;
                /* Fill with random bytes word by word */
                for (int i = 0; i < chunk; i += 4) {
                    uint32_t r = esp_random();
                    int left = chunk - i;
                    memcpy(rnd + i, &r, left >= 4 ? 4 : left);
                }
                fwrite(rnd, 1, chunk, f);
                fsize -= chunk;
            }
            fclose(f);
        }
        closedir(dir);
    }

    esp_err_t ret = esp_spiffs_format(ESPM_STORE_PARTITION);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "format failed: %s", esp_err_to_name(ret));
        return ESPM_ERR_STORE;
    }

    ESP_LOGW(TAG, "store wiped and formatted");
    return ESPM_OK;
}
