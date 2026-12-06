/* SPDX-License-Identifier: MIT */
/* Host model of esp_wifi.h: the two calls the registry's resource cleanup makes. */
#ifndef SIM_ESP_WIFI_H
#define SIM_ESP_WIFI_H

#include <stdbool.h>

typedef enum { WIFI_MODE_NULL = 0, WIFI_MODE_STA, WIFI_MODE_AP, WIFI_MODE_APSTA } wifi_mode_t;

static inline int esp_wifi_set_promiscuous(bool en)    { (void)en; return 0; }
static inline int esp_wifi_set_mode(wifi_mode_t mode)  { (void)mode; return 0; }

#endif
