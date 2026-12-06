/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Module Registry
 */
#ifndef ESPM_REGISTRY_H
#define ESPM_REGISTRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "espm_types.h"
#include "espm_module.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ── WiFi/BLE resource tracking flags ──────────────────── */
typedef enum {
    ESPM_RES_NONE    = 0,
    ESPM_RES_PROMISC = (1 << 0),  /* promiscuous mode active */
    ESPM_RES_AP      = (1 << 1),  /* SoftAP active */
    ESPM_RES_BLE     = (1 << 2),  /* BLE controller active */
    ESPM_RES_USB     = (1 << 3),  /* USB device (TinyUSB) stack active */
    /* Bus and signal families: append-only, never renumber. Slave roles reuse
     * UART/I2C/SPI; 1-Wire uses RMT. */
    ESPM_RES_UART    = (1 << 4),  /* UART master, also UART framing */
    ESPM_RES_I2C     = (1 << 5),  /* I2C master, also I2C slave */
    ESPM_RES_SPI     = (1 << 6),  /* SPI master, also SPI slave */
    ESPM_RES_ADC     = (1 << 7),  /* ADC */
    ESPM_RES_TWAI    = (1 << 8),  /* TWAI / CAN */
    ESPM_RES_RMT     = (1 << 9),  /* RMT, x2 per active 1-Wire line */
    ESPM_RES_DAC     = (1 << 10), /* DAC */
    ESPM_RES_PWM     = (1 << 11), /* PWM */
    ESPM_RES_PCNT    = (1 << 12), /* pulse counter */
    ESPM_RES_I2S     = (1 << 13), /* I2S (bit reserved, syscalls not yet in the table) */
    ESPM_RES_CAMERA  = (1 << 14), /* camera (bit reserved, syscalls not yet in the table) */
} espm_resource_flags_t;

/* ── Registry entry ─────────────────────────────────────── */
typedef struct {
    char            name[ESPM_NAME_MAX];
    espm_module_t   module;
    TaskHandle_t    task;
    espm_state_t    state;
    int             core_id;
    int             wd_handle;
    uint32_t        resources;    /* espm_resource_flags_t bitmask - auto-cleanup on unload */
    /*
     * Number of contexts currently executing this module's code from outside
     * its own task - in practice the dispatch task inside one of the module's
     * command handlers. Teardown must not free the module's text while this is
     * non-zero, or the borrowing task resumes in freed, zeroed memory and the
     * resulting fault is no longer attributable to a module, so it reboots the
     * device. Set 'dying' instead and let the last leaver finish the job.
     */
    volatile int    in_use;
    volatile bool   dying;
    /*
     * Task currently executing one of this module's command handlers, or NULL.
     * Only used to answer "which module does the running task belong to" when
     * a handler calls task_create - at that moment the current task is the
     * command worker, not the module's own task, so entry->task does not match.
     * Posted by espm_registry_enter only when it is NULL (the dispatcher, until
     * the worker takes over), re-pointed by espm_registry_set_borrower, cleared
     * by espm_registry_leave on the task that holds it or by
     * espm_registry_clear_borrower.
     */
    TaskHandle_t    borrower;
    /*
     * Set when this module's own task has already consumed the single stop
     * notification espm_registry_unload() sends (xTaskNotifyGive, see there)
     * from inside its own task_notify_wait() call (daemon pattern: a module
     * that loops in EXEC calls task_notify_wait() itself to know when to stop
     * looping). ulTaskNotifyTake() clears the notification count on exit, so
     * a second wait for the same notification would block forever.
     * espm_module_task reads this before re-waiting at the STOP handshake and
     * skips straight to fn(STOP) if already true. Reset to false by the
     * memset(entry, 0, ...) that _finish_teardown() and the load error paths
     * already perform, so a reused slot never inherits a stale value.
     * Internal registry bookkeeping only - never read by module code, never
     * part of the ABI surface (espm_module.h / espm_types.h / espm.h).
     */
    volatile bool   stop_consumed;
    /*
     * Set (under s_mutex) by espm_registry_unload() just before it sends the
     * stop notification. stop_consumed is only ever set when this is already
     * true: a non-zero task_notify_wait() return alone does NOT mean "stop",
     * since notification index 0 is shared with task_notify_by_name and with
     * spurious SMP inter-core increments.
     * Zeroed with the rest of the entry by memset, like stop_consumed.
     */
    volatile bool   stop_requested;
} espm_registry_entry_t;

/* ── Load configuration ─────────────────────────────────── */
typedef struct {
    const char *name;
    const void *data;
    size_t      data_size;
    int         core_id;
    uint32_t    timeout_ms;
    uint32_t    stack_size;  /* default 4096 */
    int         priority;    /* of the main task: LOWERED, never refused, to ESPM_MODULE_TASK_PRIO_MAX (4 by default), which is also the default; so is 0 or less */
    bool        verify;      /* always true in production */
    void       *exec_arg;
} espm_load_config_t;

/* The highest priority a task of a module runs at: the main task of the module (espm_load_config_t.priority) and every task it makes with task_create().
 * It is CONFIG_ESPM_MODULE_TASK_PRIO_MAX (Kconfig, 4 by default) and stays below 8, the priority of the watchdog and of espm_reap. A request above it is
 * LOWERED to it, never refused. The integrator keeps its own control tasks (the communication task, the command worker) above it, so that a module that
 * loops cannot starve the channel that stops it. */
#ifndef CONFIG_ESPM_MODULE_TASK_PRIO_MAX
#define CONFIG_ESPM_MODULE_TASK_PRIO_MAX  4     /* the Kconfig default: the host tests build without an sdkconfig */
#endif
#define ESPM_MODULE_TASK_PRIO_MAX  CONFIG_ESPM_MODULE_TASK_PRIO_MAX

/* verify=true is the safe default - only override to false in unit tests */
#define ESPM_LOAD_CONFIG_DEFAULT() { \
    .name       = NULL,              \
    .data       = NULL,              \
    .data_size  = 0,                 \
    .core_id    = ESPM_CORE_ANY,     \
    .timeout_ms = 0,                 \
    .stack_size = 4096,              \
    .priority   = ESPM_MODULE_TASK_PRIO_MAX,                 \
    .verify     = true,              \
    .exec_arg   = NULL,              \
}

espm_err_t espm_registry_init(void);
espm_err_t espm_registry_load(const espm_load_config_t *config);
/* Stop and free a module. ESPM_OK means the module is GONE from the registry, never "will be": when the stop cannot finish within this call
 * (a command handler of the module is still running, a task is inside a protected call, the last context out is freeing it) the call waits up to
 * ESPM_TEARDOWN_WAIT_MS for the module to leave the table and answers ESPM_ERR_BUSY if it has not. ESPM_ERR_NOT_FOUND: no such module - so a host
 * that gets BUSY and asks again meets either BUSY (still going down) or NOT_FOUND (it is gone: treat that as the stop having completed).
 * ESPM_ERR_BUSY has two meanings, told apart by what the stop did:
 *  - nothing was carried out: the module is still loading, or a task of it is inside a call that must not be interrupted (modem_at, modem_signal,
 *    modem_sms_send, nvs_set, nvs_get, nvs_del, for up to 300 s) - for the MAIN task only; a child inside such a call is not concerned. Only the
 *    request was recorded, and it is KEPT: when the main task leaves the call it goes back into module code with should_exit() true and a
 *    notification pending, so a module that polls runs its STOP; after ESPM_STOP_WAIT_MS the registry asks for the stop again (notification, wait,
 *    forced delete, free), and a main task that never polls and is back in a call by then ends at the next call it leaves. The check comes before the
 *    USB detach, the release of the watchdog slot and the notification.
 *  - the stop is under way (the module is dying, its watchdog slot released): a handler that does not poll should_exit() runs to its natural end,
 *    and the last context out frees the module, also after this call gave up waiting (the module is then listed ORPHANED until that moment).
 * A host that ignores a BUSY must not assume the module is gone; it asks again. */
espm_err_t espm_registry_unload(const char *name);
/* Copies up to `max` entries, under the registry lock, and returns how many. To find one module by
 * name, scan the copy: a pointer into the live table would be read after the lock is released. */
int        espm_registry_list(espm_registry_entry_t *entries, int max);

/*
 * Find the registry entry whose .text region contains 'pc'.
 * Lock-free - safe to call from exception/ISR context.
 * Returns NULL if no loaded module owns that address.
 */
const espm_registry_entry_t *espm_registry_find_by_pc(const void *pc);

/* Called by watchdog kill callback - force-deletes task if still alive, then frees IRAM */
void       espm_registry_on_module_killed(const char *name, TaskHandle_t task);

/*
 * The two hooks the firmware defines for the teardown of a module, espm_usb_detach_on_teardown(name) and espilon_cmd_unregister_by_module(name),
 * may be called more than once for the same module: a takeover that a region or a parked task turned away, then the takeover by espm_reap.
 * They must be idempotent.
 */

/*
 * Borrow a module's code from another task, around a call into it.
 *
 * enter() returns false when the module is absent or already being torn down,
 * in which case the caller must NOT call into it and must NOT call leave().
 * Every successful enter() must be matched by exactly one leave(); the last
 * leave() on a module marked dying performs the deferred unload.
 *
 * enter() also records the calling task as the module's borrower, but only when
 * no task is: a task already inside one of the module's handlers stays the
 * borrower when another command of the same module is accepted meanwhile.
 *
 * The borrow is what makes a task of the firmware belong to the module while it
 * runs one of its handlers. task_create(), nvs_set / nvs_get / nvs_del (their
 * namespace is the module's name) and the bus claims all resolve the calling task
 * to its module, and outside the borrow a task of the firmware has none. So whoever
 * runs a handler on a task of its own wraps the call in enter() (or set_borrower())
 * and leave(); without that, those calls refuse the handler (task_create() and
 * nvs_*: -1).
 *
 * The task recorded as the borrower (by enter() or set_borrower()) is the host's, not ESPM's: ESPM never deletes it. When module code
 * faults on it, ESPM takes the module over and SUSPENDS the task (vTaskSuspend); the host deletes it, once, when it recycles it. A host that
 * never does keeps a suspended task, with its stack, for good: a leak, not a corruption. Before this, the task was deleted from under the
 * host, which kept its handle. A fault on a task that is registered with no module (an esp_timer callback, TinyUSB, NimBLE, an event
 * handler) is not covered and the task is deleted as it was.
 */
bool       espm_registry_enter(const char *name);

/*
 * Re-point a module's borrower at the calling task.
 *
 * Needed because the borrow and the call now happen on two different tasks:
 * the dispatcher takes it (so the module cannot be freed between accepting a
 * command and running it), and the worker actually runs the handler. Ownership
 * resolution for task_create has to name the worker, or a background task
 * spawned from a handler resolves to nobody.
 */
void       espm_registry_set_borrower(const char *name);
void       espm_registry_clear_borrower(const char *name);
void       espm_registry_leave(const char *name);

/*
 * Remove the task the host lent to a module, because the host decided to recycle it (the command worker found stuck, or ended by a fault).
 *
 * Deletes `task` if and only if it is the borrower the registry holds for `name`, in one hold of the registry's lock and of the watchdog's,
 * and waits until no core runs it, so that no lock of ESPM's stays taken by a deleted task. A host that deletes the handle itself does
 * that with none of this, and twice when the task had already ended.
 *   ESPM_OK             `task` was the borrower: it is deleted and the borrower is cleared. The caller still gives back the borrow it took
 *                       with espm_registry_leave(), and does NOT delete the task itself.
 *   ESPM_ERR_NOT_FOUND  no such module, or the borrower is another task (or none): nothing was done and the task is still the caller's.
 *   ESPM_ERR_INVALID    `name` is NULL or empty, or `task` is NULL or the calling task.
 *   ESPM_ERR_BUSY       the task is inside a call that must not be interrupted (modem_at, modem_signal, modem_sms_send, nvs_set, nvs_get,
 *                       nvs_del; at most 300 s): nothing was done, the borrower is unchanged, ask again later (the next command is the
 *                       natural retry). Do NOT delete the task yourself: its lock would stay taken for the whole firmware.
 *
 * After espm_registry_recycle_borrower(), ask for the stop of the module again (espm_registry_unload()) if it is still listed: a module that a
 * previous stop gave up waiting for (ORPHANED) is freed by its last context out, or by a new stop.
 */
espm_err_t espm_registry_recycle_borrower(const char *name, TaskHandle_t task);

/*
 * Remove a task of the host's own, because the host decided to recycle it: the command worker found stuck while it ran a handler that is BUILT INTO
 * the firmware (no module is involved), or while the borrow had already moved on (espm_registry_recycle_borrower() answered NOT_FOUND).
 *
 * The host deleted that handle itself, outside ESPM's locks. A task that is inside a section of the registry's lock (a built-in handler that calls
 * espm_registry_list() takes it) or of the watchdog's lock when it is deleted leaves that lock taken for good, and the next mod_list waits for ever
 * (the same freeze as for a module task, seen from the host's side); and on a chip with two cores the victim can still be running on the other core when
 * vTaskDelete() returns, and take such a lock a moment before it is swapped out. This call deletes `task` in one hold of the registry's lock and of
 * the watchdog's, as ESPM deletes its own tasks, and waits until no core runs it.
 *
 * It deletes only a task the registry does not follow: not the main task of a module, not a child made with task_create(), not the borrower of a
 * module (espm_registry_recycle_borrower() removes that one and clears the borrow), not ESPM's own espm_reap. A task of ESPM's is ended by ESPM,
 * with its module, and deleting it from here would leave the registry, or the watchdog, holding its handle.
 *   ESPM_OK            `task` is deleted, and the caller must not delete it again: its handle is gone. No core runs it any more, unless the
 *                      wait for the other core ran out: that wait is BOUNDED to 100 ms (ESPM_REAP_WAIT_MS), and past it the call answers ESPM_OK all the
 *                      same and logs that a core may still execute the task (a task stuck with interrupts off). ESPM's two locks are held for the length
 *                      of the wait. What the victim holds OUTSIDE ESPM - the NVS lock, lwIP's, the modem's command lock, the console, a bus - stays
 *                      taken: only the regions of the registry keep a task from being deleted inside those, and a task the registry does not follow
 *                      has none.
 *   ESPM_ERR_INVALID   `task` is NULL, or the calling task, or a task the registry follows (above). Nothing was done.
 *   ESPM_ERR_BUSY      the registry still has a protected call recorded for the task (modem_at, nvs_set and the like, at most 300 s): nothing was
 *                      done, ask again later. A task that never ran module code has none, so a host that only passes its own tasks does not meet it.
 * Lock order for a caller that holds a lock of its own around the call (components/comm/process.c holds net_send_lock): that lock first, then the
 * registry's, never the other way round, as for espm_registry_recycle_borrower().
 */
espm_err_t espm_registry_delete_host_task(TaskHandle_t task);

/* ── Child tasks ────────────────────────────────────────────
 *
 * A module can spawn background tasks with task_create(). Until now the
 * registry knew nothing about them: xTaskCreate was called with a NULL handle
 * out-param, so the handle was discarded, and teardown only ever notified and
 * force-deleted the module's main task. The child kept running, the module's
 * text was freed under it, and the next instruction fetch landed in zeroed
 * memory - which panic isolation cannot attribute to a module, because the
 * registry slot is already cleared. The board rebooted.
 *
 * Ownership is resolved from the FreeRTOS task handle, deliberately, rather
 * than from the caller's return address: a return-address scheme breaks on
 * RISC-V, where GCC turns a terminal `task_exit()` into a tail call, tears the
 * frame down first, and leaves the return address pointing at firmware instead
 * of module text. Handles are ordinary FreeRTOS values and behave the same on
 * every target.
 */
void       espm_registry_child_exit(void);

/* Checkpoint used by the yielding syscalls, so a background loop unwinds
 * without its author having to write anything special. */
bool       espm_child_should_stop(void);
void       espm_child_stop_now(void);   /* never returns */
bool       espm_registry_should_exit(void);

/* Resource tracking - called from syscall wrappers to mark open/closed WiFi resources */
void       espm_registry_resource_set(TaskHandle_t task, uint32_t flags);
void       espm_registry_resource_clear(TaskHandle_t task, uint32_t flags);

/*
 * Mark that 'task' (the caller's own task, passed by the syscall wrapper
 * via xTaskGetCurrentTaskHandle()) has just consumed the stop notification
 * through task_notify_wait(). Only records it when 'task' is the module's MAIN
 * task and espm_registry_unload() has actually requested a stop; any other
 * caller or notification is ignored. See espm_registry_entry_t.stop_consumed.
 */
void       espm_registry_mark_stop_consumed(TaskHandle_t task);

#ifdef __cplusplus
}
#endif

#endif /* ESPM_REGISTRY_H */
