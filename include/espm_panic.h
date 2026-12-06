/* SPDX-License-Identifier: MIT */
/*
 * espm_panic.h - Module-aware exception handler
 *
 * P2a: installs Xtensa user-exception hooks so that faults originating
 * inside a loaded module's IRAM are caught, the module is purged, and
 * the device continues running.  Kernel faults fall through to a hard
 * reset via esp_restart_noos().
 */
#ifndef ESPM_PANIC_H
#define ESPM_PANIC_H

/**
 * Install exception handlers on all cores.
 * Must be called after the scheduler and IPC tasks are up.
 * Typically called from espm_registry_init().
 */
void espm_panic_init(void);

#endif /* ESPM_PANIC_H */
