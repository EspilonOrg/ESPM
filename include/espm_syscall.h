/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Syscall Table Initialization
 */
#ifndef ESPM_SYSCALL_H
#define ESPM_SYSCALL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "espm_module.h"
#include "espm_types.h"

/**
 * Populate the syscall table: it is cleared, then each slot is given its
 * implementation, the WiFi and network slots and watchdog_feed included.
 * A slot whose feature ESPM does not implement itself (the USB device slots,
 * which the host firmware that owns the USB stack replaces after this call;
 * gpio_set_mask and gpio_get_mask) points at a function that refuses with a
 * negative error code, never at NULL.
 */
espm_err_t espm_syscall_init(espm_sys_t *sys);

/**
 * Tear down the BLE controller + NimBLE host if they are up, WITHOUT touching
 * the module registry (unlike ble_controller_deinit, which also clears the
 * caller's ESPM_RES_BLE flag). Safe no-op when BLE is already down or the build
 * has no BLE. Called by the registry's resource auto-cleanup on module unload
 * to reclaim the ~40 KB the controller holds. Blocks (stops the host task), so
 * it must run from a task context that can block - the dispatcher, never the
 * panic/exception path.
 */
void espm_ble_force_shutdown(void);

#ifdef __cplusplus
}
#endif

#endif /* ESPM_SYSCALL_H */
