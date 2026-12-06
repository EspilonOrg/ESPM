/* SPDX-License-Identifier: MIT */
/* Link-only stubs: symbols espm_registry.c references on paths the pin-guard tests
 * never take (module load, task spawn). Any call aborts, so a test that
 * wanders onto them fails loudly instead of passing on a no-op. */
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"       /* eTaskState: espm_reap looks at the state of a faulted task */
#include "espm_types.h"
#include "espm_loader.h"
#include "espm_validate.h"
#include "espm_watchdog.h"
#include "espm_watchdog_priv.h"

int espm_watchdog_register(TaskHandle_t t, const char *n, uint32_t ms) { (void)t; (void)n; (void)ms; abort(); }
/* The registry takes the watchdog's mutex around every vTaskDelete of a module task. These binaries do reach a delete (the children of a
 * module that mod_stop could not stop), and there is no watchdog in them: taking its mutex is a no-op, as the delete itself is here. */
void espm_watchdog_hold(void) {}
void espm_watchdog_release(void) {}
/* After a delete the registry waits until no core runs the victim (delete_module_task_locked). There is no scheduler in these binaries:
 * no core runs it. */
TaskHandle_t xTaskGetCurrentTaskHandleForCore(BaseType_t core) { (void)core; return NULL; }
TickType_t xTaskGetTickCount(void) { return 0; }   /* the bound of that wait reads the tick count; no core runs a victim here, so it never waits */
/* espm_registry_fault_exit() suspends the faulted task and espm_reap looks at its state; none of these binaries has a fault to end, and the
 * registry is never started in them (espm_registry_reaper_start is not reached). */
void vTaskSuspend(TaskHandle_t t) { (void)t; abort(); }
eTaskState eTaskGetState(TaskHandle_t t) { (void)t; abort(); }
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t t) { (void)t; abort(); }
void vTaskSetThreadLocalStoragePointer(TaskHandle_t t, BaseType_t i, void *v) { (void)t; (void)i; (void)v; abort(); }
uint32_t ulTaskNotifyTake(BaseType_t c, TickType_t t) { (void)c; (void)t; abort(); }
espm_err_t espm_verify_blob(const void *b, size_t n, const void **e, size_t *en) { (void)b; (void)n; (void)e; (void)en; abort(); }
espm_err_t espm_validate(const void *d, size_t n) { (void)d; (void)n; abort(); }
espm_err_t espm_load(const void *d, size_t n, espm_resolver_fn r, espm_module_t *m) { (void)d; (void)n; (void)r; (void)m; abort(); }
BaseType_t xTaskCreatePinnedToCore(void (*f)(void *), const char *n, uint32_t s, void *a, unsigned p, TaskHandle_t *h, int c)
{ (void)f; (void)n; (void)s; (void)a; (void)p; (void)h; (void)c; abort(); }
BaseType_t xTaskCreate(void (*f)(void *), const char *n, uint32_t s, void *a, unsigned p, TaskHandle_t *h)
{ (void)f; (void)n; (void)s; (void)a; (void)p; (void)h; abort(); }
/* The regions of the registry (espm_registry_region_enter/leave) push a module's watchdog deadline out and feed it at the exit; no task of these
 * binaries enters a region. Weak: a binary that links the real watchdog keeps its own. */
__attribute__((weak)) void       espm_watchdog_extend(int handle, uint32_t ms) { (void)handle; (void)ms; }
__attribute__((weak)) espm_err_t espm_watchdog_feed(int handle) { (void)handle; return ESPM_OK; }
/* should_exit() asks whether the watchdog has given up on the module (the grace window); there is no watchdog in these binaries. */
__attribute__((weak)) bool       espm_watchdog_expired(int handle) { (void)handle; return false; }
/* The package of the ESP32 the pin guard models (EFUSE_RD_CHIP_VER_PKG_ESP32*): 0 is a plain D0WD, which has no pins inside the package. */
__attribute__((weak)) uint32_t g_espm_pkg_ver_host = 0;
