/* SPDX-License-Identifier: MIT */
#pragma once
typedef enum { WIFI_MODE_STA = 1 } wifi_mode_t;
int esp_wifi_set_promiscuous(int on);
int esp_wifi_set_mode(wifi_mode_t m);
