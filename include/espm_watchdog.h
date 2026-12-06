/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Per-Module Watchdog
 */
#ifndef ESPM_WATCHDOG_H
#define ESPM_WATCHDOG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "espm_types.h"

/**
 * Callback invoked when a module's watchdog fires, once the grace period that
 * follows the soft-kill notification has run out. The task has been notified, not
 * deleted: deleting it, if it is still there, is up to the callback.
 *
 *   name   - the name the task was registered under.
 *   task   - the handle the slot held when it expired. By the time the callback
 *            runs the task may have exited, and its handle may have been given to
 *            another task: it is not an identity.
 *   handle - the slot that expired, as espm_watchdog_register() returned it. The
 *            slot is not handed out again until the callback returns, so for that
 *            whole window the index names ONE registration. A callback whose
 *            owner no longer holds that slot (it stopped the module meanwhile, or
 *            loaded another one under the same name) has nothing left to do and
 *            must not touch the module that now carries the name.
 */
typedef void (*espm_watchdog_kill_cb_t)(const char *name, TaskHandle_t task, int handle);

/**
 * Create the watchdog checker task (runs every 500 ms).
 */
espm_err_t espm_watchdog_start(UBaseType_t priority, BaseType_t core);

/**
 * Register a task for watchdog monitoring.
 * Returns a handle (>= 0) or a negative espm_err_t on failure.
 */
int espm_watchdog_register(TaskHandle_t task, const char *name,
                           uint32_t timeout_ms);

/**
 * Feed (reset) the watchdog for the given handle.
 */
espm_err_t espm_watchdog_feed(int handle);

/**
 * Unregister a previously registered handle.
 */
espm_err_t espm_watchdog_unregister(int handle);

/**
 * Set the callback invoked when a watched task is killed.
 */
void espm_watchdog_set_kill_cb(espm_watchdog_kill_cb_t cb);

#ifdef __cplusplus
}
#endif

#endif /* ESPM_WATCHDOG_H */
