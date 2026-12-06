/* SPDX-License-Identifier: MIT */
/* Host model of esp_log.h: every line goes to stderr, which the runner captures per case. */
#ifndef SIM_ESP_LOG_H
#define SIM_ESP_LOG_H

void sim_log(char lvl, const char *tag, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

#define ESP_LOGE(t, ...) sim_log('E', t, __VA_ARGS__)
#define ESP_LOGW(t, ...) sim_log('W', t, __VA_ARGS__)
#define ESP_LOGI(t, ...) sim_log('I', t, __VA_ARGS__)
#define ESP_LOGD(t, ...) sim_log('D', t, __VA_ARGS__)
#define ESP_LOGV(t, ...) sim_log('V', t, __VA_ARGS__)

/* The log that is allowed in an exception trampoline. */
#define ESP_EARLY_LOGE(t, ...) sim_log('E', t, __VA_ARGS__)
#define ESP_EARLY_LOGW(t, ...) sim_log('W', t, __VA_ARGS__)
#define ESP_EARLY_LOGI(t, ...) sim_log('I', t, __VA_ARGS__)

#endif
