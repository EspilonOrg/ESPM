/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Espilon Syscall & Payload Manager
 * Default syscalls (PRIVATE header, src/ only).
 *
 * Points every slot an integration may leave unwired at a function that
 * returns -ENOSYS. Call once from espm_syscall_init, before wiring the real
 * implementations over them.
 */
#ifndef ESPM_SYSCALL_DEFAULTS_H
#define ESPM_SYSCALL_DEFAULTS_H

#include "espm_module.h"

void espm_syscall_defaults_install(espm_sys_t *sys);

#endif /* ESPM_SYSCALL_DEFAULTS_H */
