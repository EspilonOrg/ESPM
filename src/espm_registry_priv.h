/* SPDX-License-Identifier: MIT */
/*
 * ESPM - what the panic trampolines and the long syscalls need of the registry beyond its public API.
 *
 * Private to src/, like espm_watchdog_priv.h: espm_registry.h is vendored (the copies must not move for a call that no module and no
 * integrator makes).
 */
#ifndef ESPM_REGISTRY_PRIV_H
#define ESPM_REGISTRY_PRIV_H

#include <stdbool.h>
#include "espm_registry.h"

/*
 * The end of a task that faulted in module code. Called by the exception trampolines (espm_panic.c), in the context of the faulting task,
 * once the exception has been turned into a call of ordinary code. Never returns.
 *
 * It does three things and nothing else: it records the task and the name of its module in a table of ESPM's, under a spinlock of a
 * few instructions; it wakes espm_reap, a task of ESPM's of its own; and it SUSPENDS the calling task. It takes neither the registry's lock
 * nor the watchdog's, calls nothing of the firmware, waits for nothing and creates or deletes no task, its own included. That is what a
 * trampoline can afford: the version that took the registry's lock, deleted the module's other tasks and slept while the other core served
 * the delete did all of that on a stack the module chose (espm_registry.c, _defer_if_borrowed, records what it cost the dual-core esp32).
 *
 * The rest happens on espm_reap, which takes the registry's lock and the watchdog's for every delete and waits for the other core
 * (delete_module_task_locked). It takes the module over (espm_registry_on_module_killed, unchanged) and ends the faulted task:
 *   - the module's main task is deleted by that takeover;
 *   - a child made with task_create is deleted, and its record and its count are released;
 *   - a task the firmware LENT to the module (the borrower that espm_registry_enter() / espm_registry_set_borrower() recorded: the command
 *     worker, which runs a module's handler) is left suspended and never deleted: ESPM did not create it, and the firmware keeps its handle and
 *     removes it, once, through espm_registry_recycle_borrower(). Until then the module stays dying, and the leave that follows the
 *     recycler frees it. A suspended task keeps its stack (the worker's is 12 KB); a host with no recycler keeps it for good, which is a leak
 *     and not a corruption;
 *   - a task registered with nobody (an esp_timer callback, TinyUSB, NimBLE, an event handler) is deleted, as it always was, and not measured.
 * A child that did not fault keeps its fate: it leaves at its next checkpoint, or the stop of the module deletes it.
 *
 * Between the fault and the work of espm_reap the faulted task is a parked stack, for a few milliseconds. If espm_reap dies it stays parked:
 * a leak, not a corruption. The cleanup is bounded by one wait for the other core per task it deletes (ESPM_REAP_WAIT_MS, 100 ms), well under
 * the 2 s that the test on the board leaves a module to disappear.
 *
 * `name` is the module whose code faulted, as the trampoline read it, and it is a hint: on Xtensa the trampoline reads it from the case of the core it runs
 * on, and a task that is not pinned can have changed core since the exception, so it can be empty or another module's; on RISC-V a second fault while the
 * trampoline logs overwrites the one buffer. espm_reap takes over the module the registry knows the task under, by its HANDLE, and believes the name only for a
 * task the registry does not know.
 *
 * It has a second caller since the regions of the registry exist: espm_registry_region_leave(), for the main task of a module that was taken down while the task was inside a
 * region (below). That one runs on an ordinary task, outside any exception, and the task ends by the same rules: espm_reap deletes it. The
 * borrower does not come this way, and a child of a dying module leaves at its checkpoint instead.
 */
void espm_registry_fault_exit(const char *name) __attribute__((noreturn));

/*
 * Starts espm_reap (stack 6144 bytes, priority 8, any core). Called by espm_registry_init(), before the exception hooks are installed.
 * ESPM_ERR_ALLOC when the task cannot be created. espm_registry_init() returns it to its caller and goes no further (the exception hooks are not installed),
 * but it does not undo what it had set up: the registry's mutex, the table of syscalls and the watchdog are already up when espm_reap fails. The registry is
 * half started, not "not started"; whether the host goes on without a task to end a faulted one, which would park its
 * task for good.
 */
espm_err_t espm_registry_reaper_start(void);

/*
 * Regions: the calls a task must not be killed inside.
 *
 * A task deleted inside a call into the firmware leaves taken whatever lock that call holds, for good. The wrappers of the syscalls that can
 * hold one for long open a region around the foreign call and close it at every return: modem_at, modem_signal, modem_sms_send (the modem's
 * command lock, which the firmware's own GPRS code waits on too) and nvs_set, nvs_get, nvs_del (the NVS lock, the whole firmware's).
 *
 *   espm_registry_region_enter()  False when the calling task belongs to no module, its module is being taken down, or the table is full: the
 *                                 wrapper then answers -1 and does not make the call. True: the task is inside a region.
 *   espm_registry_region_leave()  Closes it. Does not return when the task is the main task of a module that is dying (it was taken down while
 *                                 the task was inside: by the watchdog, by the panic path): the task ends here, through the path of a fault, so
 *                                 that it never goes back into module code, whether the bound has passed or not. Nothing is noted on the task
 *                                 for it: the state of the module is what is asked. A child of a module that is dying leaves here too.
 *
 * While a task is inside a region, for at most ESPM_REGION_MAX_MS: the watchdog, mod_stop, the kill of the children and the free of the
 * module leave it alone (mod_stop and espm_registry_recycle_borrower answer ESPM_ERR_BUSY), and the module's watchdog is extended and fed at
 * the exit. A refusal is only a refusal: BUSY means that nothing was done and that the caller asks again, and no killer leaves a note on the task.
 * Past the bound the protection ends, because a task stuck that long in a driver has lost its lock whatever is done: a killer that asks then deletes
 * the task. The record of the region outlives the bound, though: the module is not freed under a main task that has not left its call.
 *
 * The bound is longer than the longest call of the covered set: modem_sms_send, 127 s (2 + 5 + 120), and modem_at, whose timeout_ms is held to
 * ESPM_MODEM_TIMEOUT_MAX_MS (espm_module.h). It counts from the entry into the call, so it includes the wait for the modem's command lock inside the
 * driver, which ESPM cannot see: a call that waited W ms is protected for ESPM_REGION_MAX_MS - W ms (espm_module.h, modem_at). The spec counts from the
 * entry and never weighed that wait; it is a limit, documented, not corrected.
 */
#ifndef ESPM_REGION_MAX_MS
#define ESPM_REGION_MAX_MS  300000
#endif

bool espm_registry_region_enter(void);
void espm_registry_region_leave(void);

/* True while `task` is inside a region that has not lapsed. For the tests, and for a host that wants to know. */
bool espm_registry_in_region(TaskHandle_t task);

#endif /* ESPM_REGISTRY_PRIV_H */
