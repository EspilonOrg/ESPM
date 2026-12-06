/* SPDX-License-Identifier: MIT */
/*
 * Host model of nvs.h: the six calls wrap_nvs_set / wrap_nvs_get / wrap_nvs_del make, over a store kept in memory
 * (sim.c): (namespace, key) -> blob. Like the real NVS it refuses an empty namespace name and one of more than 15
 * characters (NVS_NS_NAME_MAX_SIZE is 16 with the terminator), a key of more than 15 characters, a write through a
 * read-only handle, and the read-only open of a namespace nothing was ever written to. It does not model flash: a commit
 * always works and space never runs out. What a case reads back of it is declared in sim.h (sim_nvs_*).
 */
#ifndef SIM_NVS_H
#define SIM_NVS_H

#include <stddef.h>
#include <stdint.h>

#ifndef SIM_ESP_ERR_T
#define SIM_ESP_ERR_T
typedef int esp_err_t;
#define ESP_OK   0
#define ESP_FAIL (-1)
#endif

#define ESP_ERR_NVS_NOT_FOUND       0x1102
#define ESP_ERR_NVS_READ_ONLY       0x1104
#define ESP_ERR_NVS_INVALID_NAME    0x1106
#define ESP_ERR_NVS_INVALID_HANDLE  0x1107
#define ESP_ERR_NVS_KEY_TOO_LONG    0x1109
#define ESP_ERR_NVS_INVALID_LENGTH  0x110c

typedef uint32_t nvs_handle_t;
typedef enum { NVS_READONLY, NVS_READWRITE } nvs_open_mode_t;

esp_err_t nvs_open(const char *name, nvs_open_mode_t mode, nvs_handle_t *out);
esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *value, size_t length);
esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out_value, size_t *length);
esp_err_t nvs_erase_key(nvs_handle_t h, const char *key);
esp_err_t nvs_commit(nvs_handle_t h);
void      nvs_close(nvs_handle_t h);

#endif
