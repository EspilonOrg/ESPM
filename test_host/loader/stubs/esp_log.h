/* SPDX-License-Identifier: MIT */
#pragma once
/* Host stub. DEBUG lines are NOT compiled out on purpose: they evaluate their
 * arguments, so a section name read through a bad pointer faults here exactly
 * as it would on a device built at DEBUG level. */
#include <stdio.h>
#define ESP_LOGE(t, f, ...) fprintf(stderr, "E %s: " f "\n", t, ##__VA_ARGS__)
#define ESP_LOGW(t, f, ...) fprintf(stderr, "W %s: " f "\n", t, ##__VA_ARGS__)
#define ESP_LOGI(t, f, ...) fprintf(stderr, "I %s: " f "\n", t, ##__VA_ARGS__)
#define ESP_LOGD(t, f, ...) fprintf(stderr, "D %s: " f "\n", t, ##__VA_ARGS__)
