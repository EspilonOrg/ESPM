/* SPDX-License-Identifier: MIT */
/*
 * Shared scaffolding of the test_radio_*.c tests: a CHECK counter, a capture of
 * the log lines the wrapper writes, and the registry and task fakes every
 * wrapper under test calls. Each test file adds only the ESP-IDF driver fakes
 * its own wrapper needs.
 */
#ifndef RADIO_FAKES_H
#define RADIO_FAKES_H

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "espm_registry.h"   /* ESPM_RES_*, espm_registry_resource_set/clear */
#include "espm_registry_priv.h"   /* espm_registry_region_enter/leave: the calls the long syscalls make */

typedef int esp_err_t;
#define ESP_OK    0
#define ESP_FAIL  (-1)
#define ESP_ERR_TIMEOUT 0x107
#define TAG       "test"

static int g_run, g_fail;
#define CHECK(name, cond) do { g_run++; if (cond) printf("  ok   %s\n", name); \
                               else { printf("  FAIL %s\n", name); g_fail++; } } while (0)

static char g_log[1024];
static inline void log_line(const char *fmt, ...)
{
    size_t n = strlen(g_log);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_log + n, sizeof(g_log) - n - 1, fmt, ap);
    va_end(ap);
    strncat(g_log, "\n", sizeof(g_log) - strlen(g_log) - 1);
}
#define ESP_LOGE(tag, ...) log_line(__VA_ARGS__)
#define ESP_LOGW(tag, ...) log_line(__VA_ARGS__)
#define ESP_LOGI(tag, ...) log_line(__VA_ARGS__)

static uint32_t g_res;   /* the ESPM_RES_* bits the calling module holds */
void espm_registry_resource_set(TaskHandle_t t, uint32_t f)   { (void)t; g_res |= f; }
void espm_registry_resource_clear(TaskHandle_t t, uint32_t f) { (void)t; g_res &= ~f; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (TaskHandle_t)1; }

/* The region the long modem and NVS syscalls open around the foreign call. g_region_open is the depth RIGHT NOW: a fake driver reads it to say
 * whether it was called inside a region. g_region_refused is a module that is being taken down (the region cannot be entered). */
static int  g_region_open, g_region_enters, g_region_leaves;
static bool g_region_refused;
bool espm_registry_region_enter(void)
{
    if (g_region_refused) return false;
    g_region_enters++;
    g_region_open++;
    return true;
}
void espm_registry_region_leave(void) { g_region_leaves++; g_region_open--; }

#endif /* RADIO_FAKES_H */
