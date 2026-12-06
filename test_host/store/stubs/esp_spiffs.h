#pragma once
#include <stddef.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
const char *esp_err_to_name(esp_err_t e);
esp_err_t esp_spiffs_info(const char *l, size_t *t, size_t *u);
esp_err_t esp_spiffs_format(const char *l);
#include <stdbool.h>
#define ESP_ERR_INVALID_STATE 0x103
typedef struct { const char *base_path; const char *partition_label; int max_files; bool format_if_mount_failed; } esp_vfs_spiffs_conf_t;
esp_err_t esp_vfs_spiffs_register(const esp_vfs_spiffs_conf_t *c);
