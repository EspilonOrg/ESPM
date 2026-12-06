/* SPDX-License-Identifier: MIT */
/*
 * ESPM - child task creation and task ownership (PRIVATE header, src/ only).
 *
 * Not installed in include/, not part of the ABI: the syscall table and the
 * public headers do not change.
 */
#ifndef ESPM_CHILDREN_H
#define ESPM_CHILDREN_H

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "espm_types.h"          /* ESPM_NAME_MAX */

/*
 * Create a task on behalf of the module the calling task belongs to, and record
 * it as that module's child, as ONE step with respect to the registry lock.
 *
 * Creating the task and recording it afterwards left a window: a child of higher
 * priority than its creator (or one that starts on the other core) could run to
 * task_exit() before it was recorded, find nothing to release, and be recorded
 * after it was gone. See espm_registry_child_create() for how the window closes.
 *
 * Returns pdPASS when the task was created AND recorded, pdFAIL otherwise. A
 * child that cannot be recorded (the caller belongs to no loaded module, its
 * module is dying, the child table is full) is NOT created: the teardown stops
 * only the children it has recorded, and one it cannot see would go on running
 * in module text the teardown has freed. pdFAIL is also what a failing
 * xTaskCreate gives; in no case is a task left behind that nobody follows.
 */
BaseType_t espm_registry_child_create(TaskFunction_t fn, const char *name,
                                      uint32_t stack_bytes, void *arg,
                                      UBaseType_t priority);

/*
 * The registration name of the module the calling task belongs to, resolved as
 * espm_registry_child_create() resolves it: the module's own task, the task
 * borrowing the module while one of its handlers runs, or a task made by
 * task_create at any depth. The name of the task plays no part.
 *
 * Copies the name (at most ESPM_NAME_MAX - 1 characters, then the terminator) into
 * out and returns true. Returns false, leaving out untouched, when the calling
 * task belongs to no loaded module. A module that is being stopped still answers.
 *
 * Used by nvs_set / nvs_get / nvs_del, whose NVS namespace is this name.
 */
bool espm_registry_current_owner(char out[ESPM_NAME_MAX]);

/*
 * Leave as a child task: release the calling task's record and report whether it had one. Returns false, having changed nothing, when the
 * calling task is not a recorded child of a module (the module's main task, or a command handler on the firmware's worker): the caller must then
 * NOT delete the task - it is not the module's to delete. Backs task_exit().
 */
bool espm_registry_child_leave(void);

/*
 * Resources a module makes through the syscall table and must not lose when it is stopped or killed. The wrappers record each one against the
 * module the calling task belongs to (espm_own_add) and forget it when the module releases it itself (espm_own_drop); the registry gives back
 * what is still held when the module is unloaded (espm_own_release_slot, blocking) or, after a kill, on espm_reap (espm_own_sweep_orphans).
 * The table is bounded; espm_own_add answers false when it is full, and the resource is then the module's to release. A caller that belongs to
 * no module is not recorded and gets true.
 *
 * What a kind means: ESPM_OWN_SOCK an lwIP fd, ESPM_OWN_MUTEX / ESPM_OWN_QUEUE a FreeRTOS handle, ESPM_OWN_MEM a heap_caps block.
 * espm_syscall_own_release(kind, value) (espm_syscall.c) frees one record.
 */
typedef enum { ESPM_OWN_SOCK = 1, ESPM_OWN_MUTEX, ESPM_OWN_QUEUE, ESPM_OWN_MEM } espm_own_kind_t;
bool espm_own_add(espm_own_kind_t kind, intptr_t value);
void espm_own_drop(espm_own_kind_t kind, intptr_t value);
void espm_own_release_slot(int slot);
bool espm_own_sweep_orphans(void);
extern void espm_syscall_own_release(int kind, intptr_t value) __attribute__((weak));   /* absent in a build without the syscall table: nothing is released */

#endif /* ESPM_CHILDREN_H */
