/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Module Registry
 */
#include "espm_registry.h"
#include "espm_loader.h"
#include "espm_validate.h"
#include "espm_panic.h"
#include "espm_syscall.h"   /* espm_ble_force_shutdown() for resource cleanup */
#include "espm_hwguard.h"   /* bus ownership table */
#include "espm_children.h"  /* espm_registry_child_create() */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#if CONFIG_IDF_TARGET_ESP32S3
#include "soc/soc.h"        /* SOC_IROM_LOW/HIGH: the instruction-bus window of the PSRAM alias */
#endif
#include "esp_log.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>    /* snprintf, sscanf */

#include "esp_wifi.h"

static const char *TAG = "espm_reg";

/* ── External declarations ──────────────────────────────── */
extern espm_err_t espm_verify_blob(const void *blob, size_t blob_size,
                                   const void **elf_out, size_t *elf_size_out);
extern espm_err_t espm_syscall_init(espm_sys_t *sys);

/*
 * Provided by the host's command registry (components/comm/process.c in the
 * firmware). Weak on purpose: ESPM must still link standalone, and a host that
 * exposes no command registry simply has nothing to unregister.
 *
 * Must be called before espm_unload() on every teardown path. A command left
 * registered after its module's memory is freed leaves a handler pointer into
 * a freed region; the next module load can be placed there, and invoking the
 * stale command name then jumps into it. Command dispatch copies the handler
 * out and releases its own lock before calling it, so taking that lock here is
 * safe even when we run from the panic trampoline.
 */
extern __attribute__((weak))
void espilon_cmd_unregister_by_module(const char *module_name);

/*
 * Provided by the firmware's USB glue (TinyUSB), not by ESPM itself. Weak on
 * purpose, same reason as espilon_cmd_unregister_by_module above: ESPM must
 * still link standalone, and firmware builds with no USB stack have nothing
 * to detach.
 *
 * Contract: must run
 * EAGER, at the very entry of every teardown path, BEFORE _defer_if_borrowed
 * - see the call sites in espm_registry_unload() and
 * espm_registry_on_module_killed() below (on the kill path, "the entry" is the
 * moment the module is taken over, once the expiry is known to be its own: the
 * hook acts on a name, so it must not run for an expiry that is stale; on the stop path, once espm_registry_unload() has decided to go on
 * and not before a refusal). That
 * ordering is what makes the
 * detach happen even when _defer_if_borrowed returns true (panic/watchdog)
 * or the ORPHANED path skips _finish_teardown entirely: this call never
 * depends on either.
 *
 * Firmware's implementation must be non-blocking - this can run from the
 * panic trampoline, in the faulting task's own context, same constraint as
 * espilon_cmd_unregister_by_module. It must: tud_disconnect() (or logical
 * host-side disconnect), reroute every TinyUSB callback (HID/MSC/CDC/NET) to
 * a stub that answers STALL/NAK/not-ready, and mark the device unmounted and
 * mod->usb_ctx invalid - all BEFORE this function returns.
 *
 * This component provides a weak no-op; the host firmware that owns the USB
 * stack provides the real teardown.
 */
extern __attribute__((weak))
void espm_usb_detach_on_teardown(const char *name);

/*
 * Provided by the firmware's USB glue (TinyUSB), not by ESPM itself. Weak on
 * purpose, same reason as espm_usb_detach_on_teardown above: ESPM must still
 * link standalone, and firmware builds with no USB stack have nothing to
 * shut down.
 *
 * Mirrors espm_ble_force_shutdown() exactly: pure teardown, no
 * registry touch - _cleanup_resources clears ESPM_RES_USB itself below. Must
 * block (reclaims the ~40 KB TinyUSB holds), so it must run from a task
 * context that can block - the dispatcher, never the panic/watchdog path.
 * Called only from _cleanup_resources, which itself runs only from
 * espm_registry_unload.
 *
 * This component provides no symbol; the host firmware that owns the USB
 * stack provides the real teardown.
 */
extern __attribute__((weak))
void espm_usb_force_shutdown(void);

/* Smallest stack, in BYTES, a module task is given: a task that logs once needs more than the few hundred bytes a careless request can
 * name. A smaller request is raised to this, for the main task and for the tasks it makes. */
#define ESPM_TASK_STACK_MIN  2048u

/* Use the real header to avoid silent type mismatches */
#include "espm_watchdog.h"
#include "espm_watchdog_priv.h"   /* espm_watchdog_hold/release: taken around every vTaskDelete of a module task */
#include "espm_registry_priv.h"   /* espm_registry_fault_exit: the end of a task that faulted in module code */


/* ── Module entry function pointer type ─────────────────── */
typedef int (*espm_entry_fn)(espm_sys_t *sys, int cmd, void *arg);

/* ── Global syscall table ───────────────────────────────── */
static espm_sys_t s_sys;

/* ── Registry state ─────────────────────────────────────── */
static espm_registry_entry_t s_entries[ESPM_REGISTRY_MAX];
static SemaphoreHandle_t     s_mutex;

/* Fine-grained bus possession: (bus type, index) -> FREE / slot + 1 / DIRTY /
 * QUARANTINED (see espm_hwguard.h). Guarded by s_mutex. A bus stays HELD by a
 * killed module until _finish_teardown (every completed unload, including a
 * deferred one), which marks it DIRTY; the driver is removed at the next
 * claim. NEVER released in espm_registry_on_module_killed: a child of the dead
 * module may still be mid-transfer on it. */
static espm_bus_table_t      s_bus;
_Static_assert(ESPM_REGISTRY_MAX < ESPM_BUS_DIRTY,
               "slot + 1 must stay below the DIRTY/QUARANTINED sentinels");

/* ── Task wrapper argument ──────────────────────────────── */
typedef struct {
    espm_registry_entry_t *entry;
    void                  *exec_arg;
    uint32_t               wd_timeout_ms;  /* 0 = no watchdog */
} espm_task_arg_t;

/* The task that waits in espm_registry_load() for the INIT of the module in a slot, kept for the module's task to wake it.
 * The module's task used to copy the loader's handle when it started and notify it when INIT ended, however late: the loader waits 5 s, then answers and
 * goes on, and the firmware's load_task deletes itself as soon as the call returns (components/comm/loader.c), so an INIT that took longer notified the TCB
 * of a task that was gone - a write into a block the idle task had freed, maybe the TCB of the next load_task. The loader puts its handle here, under
 * s_mutex, before it creates the task, and takes it out in the hold that follows its wait. The module's task looks at the cell and notifies in ONE hold, so
 * it only wakes a task that has not taken itself out yet, which is still inside espm_registry_load(). NULL = nobody waits. Guarded by s_mutex. Side table for
 * the same reason as the claim: the entry type is vendored. */
static TaskHandle_t s_loader[ESPM_REGISTRY_MAX];

/*
 * TLS slot 1 stores the watchdog handle + 1.
 * Encoding: 0 (NULL) = not registered, N = handle (N-1).
 * This lets wrap_watchdog_feed() distinguish "unregistered" from handle 0.
 */
/* Slot 1. Slot 0 belongs to ESP-IDF's pthread, which hardcodes
 * PTHREAD_TLS_INDEX 0 and reads whatever is there as a pointer to its own key
 * list. Sharing it meant pthread dereferencing our encoded watchdog handle -
 * address 0x1 for handle 0, which is what faulted. configs/base now asks for
 * two slots so each has its own. */
#define ESPM_WDT_TLS_SLOT       1
#define ESPM_WDT_TLS_ENCODE(h)  ((void *)(intptr_t)((h) + 1))
#define ESPM_WDT_TLS_DECODE(v)  ((int)(intptr_t)(v) - 1)

/* ── Default symbol resolver ────────────────────────────── */
/*
 * Exposes GCC runtime (libgcc) symbols to dynamically loaded modules.
 * These are linked into the firmware; weak attributes ensure the
 * resolver stays valid even if a specific function isn't present.
 */
extern __attribute__((weak)) int64_t  __divdi3 (int64_t,  int64_t);
extern __attribute__((weak)) uint64_t __udivdi3(uint64_t, uint64_t);
extern __attribute__((weak)) int64_t  __moddi3 (int64_t,  int64_t);
extern __attribute__((weak)) uint64_t __umoddi3(uint64_t, uint64_t);
extern __attribute__((weak)) int64_t  __muldi3 (int64_t,  int64_t);
extern __attribute__((weak)) int64_t  __adddi3 (int64_t,  int64_t);
extern __attribute__((weak)) int64_t  __subdi3 (int64_t,  int64_t);
extern __attribute__((weak)) int64_t  __negdi2 (int64_t);
extern __attribute__((weak)) int64_t  __ashldi3(int64_t,  int);
extern __attribute__((weak)) int64_t  __ashrdi3(int64_t,  int);
extern __attribute__((weak)) uint64_t __lshrdi3(uint64_t, int);

/*
 * Byte-swap helpers for modules.
 * On Xtensa GCC generates __bswapsi2/__bswaphi2 calls for the shift/or
 * htons/htonl pattern. These symbols are inlined as ssai/src instructions
 * in the firmware binary and are NOT exported - we provide our own.
 * optimize("O0") prevents GCC from converting the body into a recursive
 * __bswapsi2 call when building the firmware.
 */
static uint32_t __attribute__((noinline, optimize("O0")))
espm_bswapsi2(uint32_t x)
{
    return ((x & 0xFFu) << 24) | ((x & 0xFF00u) << 8) |
           ((x & 0xFF0000u) >> 8) | ((x >> 24) & 0xFFu);
}

static uint16_t __attribute__((noinline, optimize("O0")))
espm_bswaphi2(uint16_t x)
{
    return (uint16_t)(((x & 0xFFu) << 8) | ((x >> 8) & 0xFFu));
}

static void *s_resolver(const char *name)
{
    /* libgcc bswap - not exported by firmware on Xtensa; use our impl */
    if (!strcmp(name, "__bswapsi2")) return (void *)espm_bswapsi2;
    if (!strcmp(name, "__bswaphi2")) return (void *)espm_bswaphi2;

    /* libgcc 64-bit arithmetic - weak: only present if actually linked */
#define _R(sym) if (!strcmp(name, #sym) && sym) return (void *)(uintptr_t)(sym)
    _R(__divdi3);  _R(__udivdi3); _R(__moddi3);  _R(__umoddi3);
    _R(__muldi3);  _R(__adddi3);  _R(__subdi3);  _R(__negdi2);
    _R(__ashldi3); _R(__ashrdi3); _R(__lshrdi3);
#undef _R

    /* libc - always present in ESP-IDF firmware (newlib) */
#define _S(sym) if (!strcmp(name, #sym)) return (void *)(uintptr_t)(&sym)
    /* stdio */
    _S(snprintf);  _S(sscanf);    _S(vsnprintf);
    /* stdlib */
    _S(strtoul);   _S(strtol);    _S(atoi);      _S(abs);
    /* string */
    _S(strlen);    _S(strnlen);
    _S(strcmp);    _S(strncmp);   _S(strcasecmp);
    _S(strcpy);    _S(strncpy);   _S(strlcpy);
    _S(strchr);    _S(strrchr);   _S(strstr);
    _S(strtok_r);
    /* memory */
    _S(memset);    _S(memcpy);    _S(memcmp);    _S(memmove);
#undef _S

    return NULL;
}

/* ── Watchdog kill adapter ──────────────────────────────── */
/*
 * espm_watchdog_set_kill_cb() expects void(*)(const char *, TaskHandle_t, int).
 * The slot that expired goes on to module_killed(), which acts only if the module
 * now carrying that name still holds it. The public
 * espm_registry_on_module_killed() has no slot to give: it is the panic path's way in.
 */
static void module_killed(const char *name, TaskHandle_t task, int expired_slot);
static bool watchdog_gave_up_on(const espm_registry_entry_t *entry);

static void wdt_kill_adapter(const char *name, TaskHandle_t task, int handle)
{
    module_killed(name, task, handle);
}

/* ── Task function ──────────────────────────────────────── */
static void espm_module_task(void *param)
{
    espm_task_arg_t *targ = (espm_task_arg_t *)param;
    espm_registry_entry_t *entry       = targ->entry;
    void                  *exec_arg    = targ->exec_arg;
    uint32_t               wd_ms       = targ->wd_timeout_ms;
    /* targ freed after INIT, below */

    /*
     * Self-register with watchdog from our own task context - this is the
     * only correct place since the shim's TLS API always targets the
     * current task.  Write before INIT so watchdog_feed() is valid
     * immediately when module code runs.
     */
    if (wd_ms > 0) {
        int h = espm_watchdog_register(xTaskGetCurrentTaskHandle(),
                                       entry->name, wd_ms);
        if (h >= 0) {
            entry->wd_handle = h;
            vTaskSetThreadLocalStoragePointer(NULL, ESPM_WDT_TLS_SLOT,
                                              ESPM_WDT_TLS_ENCODE(h));
        } else {
            ESP_LOGW(TAG, "'%s' watchdog registration failed (%d)", entry->name, h);
        }
    }

    espm_entry_fn fn = (espm_entry_fn)entry->module.entry;

    /* INIT */
    fn(&s_sys, ESPM_CMD_INIT, NULL);

    /* Unblock espm_registry_load - cmd_register() calls are done. A task notification is stored in the target TCB, so there is no shared object to manage,
     * on a single core or on two. But the TCB must still be there: an INIT longer than the loader's 5 s wait ends after the loader answered and, on the
     * firmware, after load_task deleted itself. The loader's handle is looked at and used in ONE hold, and the loader takes it out in the hold that follows its
     * wait, so a handle seen here belongs to a task that is still inside espm_registry_load() (s_loader). */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    TaskHandle_t loader_task = s_loader[entry - s_entries];
    if (loader_task) {
        xTaskNotifyGive(loader_task);
    }
    xSemaphoreGive(s_mutex);
    free(targ);

    /* EXEC once */
    fn(&s_sys, ESPM_CMD_EXEC, exec_arg);

    /*
     * A daemon module (one that loops inside EXEC, calling task_notify_wait()
     * itself to know when to stop looping) has already consumed the single
     * stop notification espm_registry_unload() sends, via
     * wrap_task_notify_wait() -> espm_registry_mark_stop_consumed(). Re-waiting
     * here would block forever: ulTaskNotifyTake() clears the notification
     * count on exit, so the one give() already given has nothing left to
     * deliver. Check the flag before waiting, not instead of it: a
     * command-only module (EXEC returns immediately, never having called
     * task_notify_wait) still needs this real wait to receive its stop.
     */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    bool already_stopped = entry->stop_consumed;
    xSemaphoreGive(s_mutex);

    /* Suspend until the module is being stopped. A notification alone is not a
     * stop (task_notify_by_name reaches this task too): the request is read
     * under the lock every time the wait returns. */
    while (!already_stopped) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        already_stopped = entry->stop_consumed || entry->stop_requested ||
                          entry->dying || watchdog_gave_up_on(entry);
        xSemaphoreGive(s_mutex);
    }

    /* STOP */
    fn(&s_sys, ESPM_CMD_STOP, NULL);

    /* Write state and task under mutex - espm_registry_unload reads them
     * from the other core on SMP; without the mutex the stores are not
     * guaranteed to be visible before the reader checks them. */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    entry->state = ESPM_STATE_STOPPED;
    entry->task  = NULL;
    /* A slot the watchdog has retired is not released here: the kill callback that follows its grace window recognises the expiry by the
     * slot still being the entry's, and takes the module over from there. Any other slot is released here and never again, as
     * espm_registry_unload does. */
    int wd_slot = -1;
    if (!watchdog_gave_up_on(entry)) {
        wd_slot = entry->wd_handle;
        entry->wd_handle = -1;
    }
    xSemaphoreGive(s_mutex);

    /* A slot left armed would notify this task's handle after the idle task has
     * freed it. */
    if (wd_slot >= 0) {
        espm_watchdog_unregister(wd_slot);
    }

    vTaskDelete(NULL);
}

/* ── Find entry by name (caller must hold mutex) ────────── */
static espm_registry_entry_t *find_entry_locked(const char *name)
{
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (s_entries[i].state != ESPM_STATE_EMPTY &&
            strncmp(s_entries[i].name, name, ESPM_NAME_MAX) == 0) {
            return &s_entries[i];
        }
    }
    return NULL;
}

/* ── Who frees a module ─────────────────────────────────────
 *
 * Up to four contexts can reach the end of a teardown: the last borrower to
 * leave (espm_registry_leave, espm_registry_child_release), mod_stop once
 * nobody is left inside (espm_registry_unload), and the watchdog or panic path
 * (module_killed). _finish_teardown hands the module's text back to the loader
 * and only then clears the entry, so a second context that looks in between
 * finds an entry with nobody inside - and frees the same text again.
 *
 * So the decision to free is a transition under s_mutex that only the first
 * context to reach it crosses: teardown_claim_locked(). Whoever calls
 * _finish_teardown holds the claim, and whoever finds the claim taken leaves
 * the entry alone, because it is being freed. The memset that empties the slot
 * drops the claim.
 *
 * Kept here and not in espm_registry_entry_t: that header is vendored, and a
 * field added to it would make the copies diverge for a bookkeeping bit that no
 * module and no integrator reads.
 */
static bool s_teardown_claimed[ESPM_REGISTRY_MAX];

/* A slot is reused. A context that looked at a module and acts on it after a pause - mod_stop sleeps 100 ms while the task stops
 * and 20 ms at a time while the borrowers leave - holds only the pointer to the slot, and "not empty, nobody inside" is just as
 * true of a module that was loaded into the slot afterwards. This generation moves each time a module takes a slot
 * (espm_registry_load), so such a context can tell a slot that still holds what it looked at from one that changed hands. Kept
 * here for the same reason as the claim: the entry type is vendored. */
static uint32_t s_slot_gen[ESPM_REGISTRY_MAX];
/* A stop turned away (BUSY) because the MAIN task was inside a protected call stays asked for. The first time that task leaves a call
 * (espm_registry_region_leave) it goes back into module code with should_exit() true and a notification pending, as after any stop, so a
 * module that polls runs its STOP; espm_reap asks for the normal stop again (notification, wait, forced delete, free) once ESPM_STOP_WAIT_MS has
 * passed. A main task that never polls and is back in a call by then ends at the next call it leaves (the path of a fault: outside every
 * lock). Per slot, under s_mutex; cleared when the slot is freed or when a stop gets past the region check. */
static bool       s_busy_stop[ESPM_REGISTRY_MAX];
static bool       s_busy_posted[ESPM_REGISTRY_MAX];     /* the first leave has handed the stop to espm_reap */
static TickType_t s_busy_deadline[ESPM_REGISTRY_MAX];
static uint32_t   s_busy_gen[ESPM_REGISTRY_MAX];
static bool       s_busy_asked[ESPM_REGISTRY_MAX];      /* espm_reap has asked for the stop again once */
static TaskHandle_t s_reaper;
static void reaper_wake(void);

/* A slot that espm_registry_load() has reserved and has not finished filling. mod_load runs on a task of its own (load_task in
 * components/comm/loader.c), mod_stop and mod_purge on the dispatcher, and nothing kept them apart: a stop that arrived while the loader
 * was verifying, relocating or waiting for INIT (up to 5 s) found a LOADED entry with no task and nobody inside, claimed it and freed
 * it under the loader. The loader then went on into a slot that was empty or already another module's: a task without an entry that no
 * mod_stop could find again, or a failed load that wiped the module which had taken the slot.
 *
 * Set in the hold that reserves the slot, cleared by the loader when it is done (the entry shows RUNNING, or the slot is given back)
 * and by _finish_teardown (a module killed during its INIT is freed by the kill path and the loader is no longer the slot's owner).
 * espm_registry_unload() refuses a slot that carries it. Side table for the same reason as the claim: the entry type is vendored. */
static bool s_loading[ESPM_REGISTRY_MAX];

/* Caller holds s_mutex. True when the slot no longer holds the module seen at generation `gen`: freed, or filled by another one. */
static bool slot_changed_locked(const espm_registry_entry_t *entry, uint32_t gen)
{
    return entry->state == ESPM_STATE_EMPTY || s_slot_gen[entry - s_entries] != gen;
}

static void refresh_any_dying_locked(void);

/* ── Regions: calls a task is not killed inside ─────────────────────────────────────────────
 *
 * A task deleted inside a call into the firmware leaves taken whatever lock that call holds, and nobody can give it back: the NVS lock
 * (the whole firmware's), the modem's command lock (esp_modem's internal_lock, private to the driver; the firmware's own GPRS reconnection
 * waits on the same one). delete_module_task_locked() protects ESPM's two locks and nothing else.
 *
 * The calls that can hold such a lock for long are covered: modem_at, modem_signal, modem_sms_send, nvs_set, nvs_get, nvs_del. Their wrappers
 * open a REGION around the foreign call (espm_registry_region_enter) and close it at every return (espm_registry_region_leave). While a task
 * is inside one, for at most ESPM_REGION_MAX_MS from the moment it entered (the wait for a lock inside the call counts: see espm_registry_priv.h):
 *   - nothing deletes it: not the watchdog or the panic path (module_killed), not mod_stop (espm_registry_unload answers ESPM_ERR_BUSY and
 *     sets only stop_requested), not the kill of the children, not the host's recycler (espm_registry_recycle_borrower answers BUSY);
 *   - the module is not freed (teardown_claim_locked refuses): the task would come back into freed text;
 *   - the watchdog does not expire the module (espm_watchdog_extend), and the exit feeds it.
 * A refusal is a refusal. ESPM_ERR_BUSY, or false from delete_module_task_locked(), means that nothing was done and that the killer asks again if it
 * can: no killer leaves a note on the task, and nothing is carried out later on its behalf (the notes of the first version of the regions were lost at the bound). What
 * lasts is the state of the module, which the takeover (module_killed) sets before it tries to delete anything: a module that is dying is one whose
 * tasks do not go back into module code. A child leaves at every checkpoint (espm_child_should_stop); the main task ends in espm_registry_region_leave
 * through the path of a fault (espm_registry_fault_exit), which takes the module over and ends the task. The task the host lent (the borrower) is not
 * ended there: the host removes it itself, and is told BUSY until it can.
 * A region older than ESPM_REGION_MAX_MS protects nothing: a task stuck that long in a driver has lost the lock whatever is done, and the module
 * must not be kept for ever. A killer that asks past the bound deletes the task like any other (both locks, the wait for the other core). The record
 * of the region does not go with the bound: it goes when the task leaves the call or is deleted, and until then the module is not freed under that
 * task (teardown_claim_locked), the bound passed or not. The bound is looked at where a region is consulted, not by a timer. All of this is guarded
 * by s_mutex. */
#define ESPM_REGION_SLOTS   32      /* main tasks, children and the lent worker: see the assert under ESPM_MAX_CHILDREN */

typedef struct {
    TaskHandle_t task;              /* NULL = free */
    int          owner;             /* the slot of the module in s_entries */
    TickType_t   since;             /* tick of the entry: the bound counts from here */
    bool         lapsed;            /* the bound has passed with the task still inside the call: the record stays until the task leaves or is deleted; the protection is over */
} espm_region_t;

static espm_region_t s_region[ESPM_REGION_SLOTS];

/* Caller holds s_mutex. The record of `task`, lapsed or not, or NULL. */
static espm_region_t *region_slot_locked(TaskHandle_t task)
{
    if (task == NULL) {
        return NULL;
    }
    for (int i = 0; i < ESPM_REGION_SLOTS; i++) {
        if (s_region[i].task == task) return &s_region[i];
    }
    return NULL;
}

/* Caller holds s_mutex. True while the record still protects its task: the bound has not passed. The first look past it makes the record lapse for good,
 * so that a tick counter that wraps cannot bring the protection back. The record itself stays: the task is still inside the call. */
static bool region_protects_locked(espm_region_t *region)
{
    if (region->lapsed) {
        return false;
    }
    TickType_t bound = pdMS_TO_TICKS(ESPM_REGION_MAX_MS);
    if (bound == 0) bound = 1;
    if ((TickType_t)(xTaskGetTickCount() - region->since) >= bound) {
        ESP_LOGW(TAG, "a task has been inside a protected call for more than %d ms: it is not protected any more", ESPM_REGION_MAX_MS);
        region->lapsed = true;
        return false;
    }
    return true;
}

/* Caller holds s_mutex. The open region of `task` that still protects it, or NULL. A region past its bound protects nothing. */
static espm_region_t *region_of_task_locked(TaskHandle_t task)
{
    espm_region_t *region = region_slot_locked(task);
    return (region != NULL && region_protects_locked(region)) ? region : NULL;
}

/* Caller holds s_mutex. True when a task of the module in `entry` is inside a region that has not lapsed. */
static bool module_in_region_locked(const espm_registry_entry_t *entry)
{
    const int idx = (int)(entry - s_entries);
    for (int i = 0; i < ESPM_REGION_SLOTS; i++) {
        if (s_region[i].task != NULL && s_region[i].owner == idx && region_of_task_locked(s_region[i].task) != NULL) {
            return true;
        }
    }
    return false;
}

/* Caller holds s_mutex. True when a task of the module in `entry` has not left a call it entered, whether the bound has passed or not. This is what keeps the
 * free of the module: past the bound a killer may delete the task, but until the task is gone or out, the module's text is not freed under it. */
static bool module_in_a_call_locked(const espm_registry_entry_t *entry)
{
    const int idx = (int)(entry - s_entries);
    for (int i = 0; i < ESPM_REGION_SLOTS; i++) {
        if (s_region[i].task != NULL && s_region[i].owner == idx) {
            return true;
        }
    }
    return false;
}

/* Caller holds s_mutex. A task that is ending (it faulted inside a call, a child that leaves) has no region any more. */
static void region_drop_locked(TaskHandle_t task)
{
    for (int i = 0; i < ESPM_REGION_SLOTS; i++) {
        if (s_region[i].task == task) s_region[i].task = NULL;
    }
}

/* Caller holds s_mutex. Something decided to take the module down while a task of it is inside a region: the module is marked dying, and nothing else is
 * done or noted. The tasks of a dying module end by themselves: a child at its next checkpoint or when it leaves the call, the main task in
 * espm_registry_region_leave. */
static void module_going_down_locked(espm_registry_entry_t *entry)
{
    entry->dying = true;
    refresh_any_dying_locked();
}

/* Defined with the table of the faulted tasks, at the end of this file. */
static void faulted_forget(TaskHandle_t task);
static bool faulted_has(TaskHandle_t task);

/* Caller holds s_mutex. Delete a task that belongs to a module (its main task or one of its children).
 *
 * A task deleted while it holds a FreeRTOS mutex never gives it back. A module task takes two of ESPM's, in a loop: s_mutex (every
 * should_exit(), and the checkpoint of delay_ms, watchdog_feed and task_notify_wait once a module is dying) and the watchdog's (every
 * watchdog_feed). Deleted from outside while it sat in one of those sections, it left the registry (or the watchdog) locked for ever:
 * the next mod_list, or the delete's own next step, waited on a lock nobody could give, and the board went deaf with the TCP
 * keepalive still answering (the freeze of the classic on the bench).
 *
 * The caller holds s_mutex across the delete and this takes the watchdog's mutex too (order: s_mutex, then the watchdog's, the only
 * nesting that exists). The victim is then outside both sections, or waiting for one, and a task that waits can be deleted safely.
 * That holds at once on a single-core chip (C6, C3): the only task that runs is the caller, so a victim is off the CPU by construction. It
 * holds only after the wait below on a chip with two cores (esp32, S3): there the victim can still be running on the other core when
 * vTaskDelete() returns, and nothing above keeps it out of either section until it is off that core.
 *
 * It protects ESPM's two locks and nothing else. A victim inside a syscall holds the locks of that syscall (the console, lwIP, NVS, the
 * modem, a bus driver), and deleting it there still leaves them taken: see the comment on the regions of the registry.
 *
 * On a chip with two cores the delete does not end the victim before it returns. vTaskDelete() of a task that is running on the
 * OTHER core lists it as deleted, sends that core a yield request and returns: the victim goes on running until the other core serves the
 * request. ESP-IDF v5.3.2, components/freertos/FreeRTOS-Kernel/tasks.c: 1369-1373 finds the victim on the other core, 1389 lists it,
 * 1413 sends the request ("so that the task is swapped out"), 1462 returns; the request is a cross-core interrupt (components/esp_system/
 * crosscore_int.c:107-121, vPortYieldOtherCore in portable/xtensa/port.c:544), served once that core has interrupts on again; and
 * eTaskGetState() answers eRunning for such a task until then (tasks.c:1613). So a lock this call gives back right after vTaskDelete() can
 * be taken by a victim that polls should_exit() in a tight loop a moment before it is swapped out for good: the lock then belongs to a task
 * that is never scheduled again, the freeze the two holds above were made to prevent, on the dual-core classic (the C6 has one core, and
 * there the victim is off the CPU when the call returns).
 *
 * So this waits, with both locks still held, until no core runs the victim. It asks the kernel which task each core is running
 * (xTaskGetCurrentTaskHandleForCore, idf_additions.h:162) and never looks into the victim's TCB, which the idle task may free as soon as the
 * victim is off the core (tasks.c:4591). The wait is bounded: a victim still on a core after ESPM_REAP_WAIT_MS is stuck with interrupts
 * off, the board is in trouble already, and this goes on as the delete always did. */
#define ESPM_REAP_WAIT_MS   100

/* The core that is running `task` now, or -1 when none is. */
static int core_of_task(TaskHandle_t task)
{
    for (int core = 0; core < (int)portNUM_PROCESSORS; core++) {
        if (xTaskGetCurrentTaskHandleForCore(core) == task) {
            return core;
        }
    }
    return -1;
}

/* True while `task` is the task one of the cores is running. */
static bool task_runs_on_a_core(TaskHandle_t task)
{
    return core_of_task(task) >= 0;
}

/* Returns false, and deletes nothing, when the task is inside a region that still protects it (see above): it is not killed inside a call that holds a lock
 * nobody can give back. The caller is told, and asks again if it can; nothing is noted for it. Past the bound the task is deleted like any other. */
static bool delete_module_task_locked(TaskHandle_t task)
{
    if (region_of_task_locked(task) != NULL) {
        return false;
    }

    espm_watchdog_hold();
    vTaskDelete(task);

    TickType_t step = pdMS_TO_TICKS(1);
    if (step == 0) step = 1;
    const TickType_t limit = pdMS_TO_TICKS(ESPM_REAP_WAIT_MS);
    const TickType_t start = xTaskGetTickCount();
    while (task_runs_on_a_core(task) && (TickType_t)(xTaskGetTickCount() - start) < limit) {
        vTaskDelay(step);
    }
    if (task_runs_on_a_core(task)) {
        ESP_LOGW(TAG, "a deleted module task is still on a core after %d ms: a lock it took may stay taken", ESPM_REAP_WAIT_MS);
    }
    /* The victim is off its core: it can no longer write the table of the faulted tasks, so the case it may have left there is emptied now, and
     * no handle outlives its task (see the table, below). Last, and inside the watchdog's hold: the spinlock of the table is the innermost lock. */
    region_drop_locked(task);       /* the record of a lapsed region stays with the task until the task leaves the call or is deleted: it ends with the task */
    faulted_forget(task);
    espm_watchdog_release();
    return true;
}

/* Caller holds s_mutex. True when `task` faulted and has not finished parking itself: its case is in the table of the faulted tasks (the trampoline writes it
 * before it wakes espm_reap) and the kernel does not show it suspended yet. The task is then between xTaskNotifyGive() and vTaskSuspend(NULL) of its trampoline,
 * possibly on the other core, and a delete that gets there first is followed by the suspend of a deleted task. The old trampoline took the registry's lock,
 * so such a task waited, and a task that waits can be deleted; the present trampoline takes nothing and does not wait. The case is looked up first, under s_mutex:
 * delete_module_task_locked() empties the case of a task it deleted, so a handle that is still in the table belongs to a task whose TCB is there. A task that has not
 * faulted yet, or not reached the table, is not seen by this: the window of a few instructions before the trampoline writes its case stays. */
static bool task_is_parking_locked(TaskHandle_t task)
{
    return task != NULL && faulted_has(task) && eTaskGetState(task) != eSuspended;
}

/* What delete_main_task() found. MAIN_GONE: nothing to delete, the task left by itself or the slot changed hands. MAIN_DELETED: deleted, entry->task is NULL.
 * MAIN_IN_REGION: the task is inside a region, nothing was done. MAIN_PARKING: the task faulted and has not finished parking itself, nothing was done. In the last
 * two the task is still the module's: the module must not be freed under it. */
typedef enum { MAIN_GONE = 0, MAIN_DELETED, MAIN_IN_REGION, MAIN_PARKING } main_delete_t;

/* Delete the main task of the module in `entry`, if the entry still shows it. The look and the delete are ONE hold of s_mutex:
 * entry->task is cleared under s_mutex by the task itself when it leaves (its last step before vTaskDelete(NULL)), so a handle that is
 * still there under the lock belongs to a task that has not started to leave, and it cannot start while this call holds the lock. A
 * task that left by itself between the caller's look and this call, or a slot that changed hands, is left alone: deleting its handle
 * would delete a TCB that is waiting to be reclaimed, or the task of another module. Says what it found (main_delete_t). */
static main_delete_t delete_main_task(espm_registry_entry_t *entry, TaskHandle_t task, uint32_t gen)
{
    main_delete_t result = MAIN_GONE;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (!slot_changed_locked(entry, gen) && entry->task == task) {
        /* entry->task is cleared once the task is really gone, not before: a delete that is turned away because the task is inside a
         * region leaves a task that still belongs to its module, so that should_exit() keeps answering it. False then, like for a task that
         * left by itself: the caller looks at module_in_region_locked() to tell the two apart. */
        if (task_is_parking_locked(task)) {
            result = MAIN_PARKING;              /* it faulted too and is on its way to vTaskSuspend(NULL): its own case does the takeover once it is parked */
        } else if (delete_module_task_locked(task)) {
            entry->task = NULL;
            result = MAIN_DELETED;
        } else {
            result = MAIN_IN_REGION;
        }
    }
    xSemaphoreGive(s_mutex);
    return result;
}

/* Caller holds s_mutex. True for exactly one caller per life of the entry.
 *
 * Taking the claim also marks the entry dying, in the same hold. The claim is the decision to free the module's text, and
 * espm_registry_enter() - the door a new context comes in by - looks at `dying` and at nothing else. mod_stop with nobody inside
 * used to take the claim and leave `dying` false (the other callers have it set already: the last leaver and the kill path require
 * it, and the wait of mod_stop sets it when it sees someone inside), so a command already looked up could enter between the claim
 * and the end of the free and run in text the loader was handing back. Setting both here means no caller can hold the claim without
 * refusing new contexts. The mark also reaches what else reads `dying` (a bus claim, task_create, should_exit()), and they all
 * refuse a module that is going away. */
static bool teardown_claim_locked(espm_registry_entry_t *entry)
{
    bool *claimed = &s_teardown_claimed[entry - s_entries];
    if (*claimed) {
        return false;
    }
    if (module_in_a_call_locked(entry)) {
        return false;       /* a task of the module has not left a protected call, the bound passed or not: it would come back into freed text. Its exit completes the free */
    }
    *claimed = true;
    entry->dying = true;
    refresh_any_dying_locked();
    return true;
}

/* ── Deferred teardown ──────────────────────────────────────
 *
 * Freeing a module's text while another task is executing inside it makes that
 * task resume in freed, zeroed memory. The resulting fault is no longer
 * attributable to a module - its registry slot is gone by then - so it reaches
 * the generic panic handler and reboots the device. Observed on both families
 * with a module faulting in its daemon task while one of its command handlers
 * was still on the dispatch task's stack.
 *
 * So: if anyone is inside the module, mark it dying and leave the memory
 * alone. espm_registry_leave() finishes the job once the last borrower is out,
 * from a context that is by then outside the module's code.
 */
static void forget_children_locked(const char *name);
static int  kill_children(espm_registry_entry_t *entry, const char *name, uint32_t gen);
static espm_registry_entry_t *find_owner_of_task_locked(TaskHandle_t task);
static espm_registry_entry_t *owner_of_current_locked(void);
/* Hands the end of a teardown to espm_reap (false: no reaper, the caller finishes it itself). The claim is already taken. */
static bool reaper_finish_later(espm_registry_entry_t *entry);

/* ── Resources a module holds through the syscall table ─────────────────────
 *
 * Sockets, mutexes, queues and caps_malloc blocks are made by calls that go straight to lwIP, FreeRTOS and the heap. A module that is stopped or
 * killed while it holds one gives it back to nobody, and lwIP has a handful of sockets for the whole board. Each such call records the handle here,
 * against the module the calling task belongs to, and forgets it when the module releases it itself.
 *
 * Two ways out, both bounded by this one table (ESPM_OWN_MAX records for all modules together):
 *  - the clean unload (_cleanup_resources, dispatcher context) releases what the module still holds, blocking if it must;
 *  - every teardown (_finish_teardown, also the panic and watchdog path, which must not block) only marks what is left as orphaned, so that a slot
 *    loaded again does not inherit it, and wakes espm_reap, which releases the orphans on its own stack.
 * A record that finds the table full is not kept: the call still succeeds, and the resource is one the module must release itself (counted in
 * s_own_untracked, reported once).
 *
 * The release itself is espm_syscall_own_release (espm_syscall.c); a build without it releases nothing. */
#define ESPM_OWN_MAX    128
#define ESPM_OWN_BATCH  8       /* records released per pass, outside the lock */
enum { OWN_FREE = 0, OWN_HELD = 1, OWN_ORPHAN = 2 };
typedef struct {
    uint8_t  state;
    uint8_t  kind;      /* espm_own_kind_t */
    uint8_t  slot;      /* index of the owning registry entry (OWN_HELD only) */
    intptr_t value;     /* the fd or the pointer */
} own_rec_t;
static own_rec_t s_own[ESPM_OWN_MAX];
static uint32_t  s_own_untracked;

bool espm_own_add(espm_own_kind_t kind, intptr_t value)
{
    bool ok = true;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    if (entry) {
        int free_i = -1;
        for (int i = 0; i < ESPM_OWN_MAX; i++) {
            if (s_own[i].state == OWN_FREE) { free_i = i; break; }
        }
        if (free_i >= 0) {
            s_own[free_i].state = OWN_HELD;
            s_own[free_i].kind  = (uint8_t)kind;
            s_own[free_i].slot  = (uint8_t)(entry - s_entries);
            s_own[free_i].value = value;
        } else {
            if (s_own_untracked++ == 0) {
                ESP_LOGW(TAG, "resource table full (%d): further sockets, mutexes, queues and blocks are not reclaimed on unload", ESPM_OWN_MAX);
            }
            ok = false;
        }
    }
    xSemaphoreGive(s_mutex);
    return ok;
}

void espm_own_drop(espm_own_kind_t kind, intptr_t value)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    if (entry) {
        for (int i = 0; i < ESPM_OWN_MAX; i++) {
            if (s_own[i].state == OWN_HELD && s_own[i].slot == (uint8_t)(entry - s_entries) &&
                s_own[i].kind == (uint8_t)kind && s_own[i].value == value) {
                s_own[i].state = OWN_FREE;
                break;
            }
        }
    }
    xSemaphoreGive(s_mutex);
}

/* Takes up to ESPM_OWN_BATCH records of the given state (of the given slot, for OWN_HELD) out of the table, releases them with the lock
 * given back, and answers whether it took any. */
static bool own_release_batch(uint8_t state, int slot)
{
    own_rec_t batch[ESPM_OWN_BATCH];
    int n = 0;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    for (int i = 0; i < ESPM_OWN_MAX && n < ESPM_OWN_BATCH; i++) {
        if (s_own[i].state == state && (state != OWN_HELD || s_own[i].slot == slot)) {
            batch[n++] = s_own[i];
            s_own[i].state = OWN_FREE;
        }
    }
    xSemaphoreGive(s_mutex);

    for (int i = 0; i < n; i++) {
        if (espm_syscall_own_release) espm_syscall_own_release(batch[i].kind, batch[i].value);
    }
    return n > 0;
}

/* Everything the module in this slot still holds. Blocks (a socket close takes lwIP's lock): never from the panic path. */
void espm_own_release_slot(int slot)
{
    while (own_release_batch(OWN_HELD, slot)) { }
}

/* Caller holds s_mutex. Non-blocking: the records stay, no longer tied to a slot. */
static bool own_orphan_slot_locked(int slot)
{
    bool any = false;
    for (int i = 0; i < ESPM_OWN_MAX; i++) {
        if (s_own[i].state == OWN_HELD && s_own[i].slot == slot) {
            s_own[i].state = OWN_ORPHAN;
            any = true;
        }
    }
    return any;
}

/* One batch of orphans, on espm_reap. True when more remain. */
bool espm_own_sweep_orphans(void)
{
    return own_release_batch(OWN_ORPHAN, -1);
}

static void _finish_teardown(espm_registry_entry_t *entry)
{
    char name[ESPM_NAME_MAX];
    strlcpy(name, entry->name, ESPM_NAME_MAX);

    espm_unload(&entry->module);
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    /* Drop child records before the slot goes away, so a handle FreeRTOS
     * later reuses cannot be matched back to a module that no longer exists. */
    forget_children_locked(name);
    const bool orphans = own_orphan_slot_locked((int)(entry - s_entries));
    /* HELD -> DIRTY, table only: this runs on the panic trampoline too, so no
     * driver call here (the claimer removes the driver). */
    espm_bus_dirty_owner(&s_bus, (uint8_t)((entry - s_entries) + 1));
    memset(entry, 0, sizeof(*entry));
    s_busy_stop[entry - s_entries] = false;
    s_busy_posted[entry - s_entries] = false;
    s_busy_asked[entry - s_entries] = false;
    s_teardown_claimed[entry - s_entries] = false;
    s_loading[entry - s_entries] = false;
    refresh_any_dying_locked();
    xSemaphoreGive(s_mutex);
    if (orphans) reaper_wake();
}

/*
 * How long teardown waits for borrowers to leave before giving up.
 *
 * REASONED, NOT MEASURED. Modules that poll should_exit() do so on their own
 * tick, and the ones in tree today range from 10 ms to 2000 ms between checks,
 * so no single number is right for all of them. 500 ms covers the fast ones
 * with margin and gives up on the slow ones rather than blocking the command
 * channel, which is the trade this cap exists to make: mod_stop and mod_purge
 * run inline on the task that also reads incoming frames, so every millisecond
 * spent here is a millisecond the device is deaf.
 *
 * Measure it under WiFi load before trusting it.
 */
#define ESPM_TEARDOWN_WAIT_MS   500
#define ESPM_TEARDOWN_STEP_MS   20
/* Time the WiFi event loop gets to process the cleanup events before a module's PSRAM is freed. */
#define ESPM_CLEANUP_SETTLE_MS  20
/* How long mod_stop waits for the main task of a module to leave by itself after its stop notification, and how often it looks.
 *
 * The stop is visible to should_exit() from the moment it is requested (entry->stop_requested, set in the hold that sends the
 * notification), so a task whose loop is `while (!should_exit()) { ...; delay_ms(n); }`, the loop this API presents as the norm,
 * leaves within one pass of its loop and runs its STOP, and mod_stop goes on as soon as the task has left. The wait used to be ONE sleep
 * of 100 ms with the verdict at the end, and should_exit() read `dying`, which mod_stop sets only after that verdict: such a loop could
 * not see the stop in time, was deleted at every mod_stop at an arbitrary point of its loop, and its STOP never ran.
 *
 * REASONED, NOT MEASURED. 500 ms is the cap of the wait for borrowers (ESPM_TEARDOWN_WAIT_MS). A task that polls more slowly is deleted as
 * before, after the wait, and safely (delete_module_task_locked). mod_stop runs on the dispatcher, so for a main task that never leaves
 * this is time the device is deaf: 500 ms against 100 before.
 *
 * Not done on purpose: waking the task with xTaskAbortDelay(). It would end a delay_ms() at once, but it cannot tell a delay from a
 * wait on s_mutex (or any other lock) taken with portMAX_DELAY, whose failed take this code does not check and whose give would then
 * come from a task that does not hold the lock. */
#define ESPM_STOP_WAIT_MS       500
#define ESPM_STOP_POLL_MS       10

/* The answer of a stop that is not finished by this call: OK only when the module is really gone from the registry (waiting up to wait_ms for
 * the context that finishes it), BUSY while it is still listed - the stop is under way, ask again; once it is gone the next ask finds no module. */
static espm_err_t answer_when_removed(espm_registry_entry_t *entry, uint32_t gen, uint32_t wait_ms)
{
    for (uint32_t waited = 0; ; waited += ESPM_TEARDOWN_STEP_MS) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        bool gone = slot_changed_locked(entry, gen);
        xSemaphoreGive(s_mutex);
        if (gone) return ESPM_OK;
        if (waited >= wait_ms) return ESPM_ERR_BUSY;
        vTaskDelay(pdMS_TO_TICKS(ESPM_TEARDOWN_STEP_MS));
    }
}

/*
 * Returns false to the ONE context that is to free the module now: nobody is
 * inside and this call took the claim (teardown_claim_locked), so the caller
 * goes on to _finish_teardown. Returns true when the free is not the caller's
 * to do: deferred to the last leaver, already taken by another context, gone
 * (freed, and perhaps the slot filled again: see s_slot_gen), or abandoned
 * entirely because the wait ran out.
 *
 * `gen` is the generation of the slot when the caller looked the module up. It
 * is checked under the lock at every look at the slot below, because the caller
 * has slept since (the stop of its task) and the wait sleeps again: a slot that
 * changed hands holds somebody else's module, which is not this call's to claim
 * or to mark.
 *
 * Only espm_registry_unload calls this, and it can afford to block: it runs on
 * the dispatcher, which is where the wait and, past the cap, the force-delete
 * belong. espm_registry_on_module_killed runs from the panic trampoline, in the
 * context of the task that just faulted - blocking there for half a second and
 * deleting sibling tasks from an exception context rebooted the dual-core esp32
 * (the test was green on the single-core C6, red on the classic). It decides
 * under its own lock, in the hold that takes the module over, and defers to the
 * last leaver exactly as it always did.
 */
static bool _defer_if_borrowed(espm_registry_entry_t *entry, const char *name, uint32_t gen)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (slot_changed_locked(entry, gen)) {
        xSemaphoreGive(s_mutex);
        return true;        /* the module this call came for is gone */
    }
    bool borrowed = (entry->in_use > 0);
    int  n        = entry->in_use;
    bool mine     = false;
    if (borrowed) {
        entry->dying = true;   /* seen by the checkpoint from now on */
        refresh_any_dying_locked();
    } else {
        mine = teardown_claim_locked(entry);
        if (!mine && module_in_a_call_locked(entry)) {
            /* The claim was refused because a task of the module is inside a protected call (it entered one after mod_stop looked): the
             * module is not freed under it, and that task ends when it leaves, because the module is dying. */
            module_going_down_locked(entry);
        }
    }
    xSemaphoreGive(s_mutex);

    if (!borrowed) {
        return !mine;
    }

    ESP_LOGW(TAG, "'%s' still running in %d context(s) - waiting", name, n);

    /* Give whoever is still inside a chance to notice `dying` and leave. A
     * child that exits during this window takes the last-leaver path and frees
     * the module itself, so we must re-check the slot each round rather than
     * trusting the pointer we came in with. */
    for (uint32_t waited = 0; waited < ESPM_TEARDOWN_WAIT_MS;
         waited += ESPM_TEARDOWN_STEP_MS) {
        vTaskDelay(pdMS_TO_TICKS(ESPM_TEARDOWN_STEP_MS));

        xSemaphoreTake(s_mutex, portMAX_DELAY);
        bool gone  = slot_changed_locked(entry, gen);
        bool clear = (entry->in_use == 0);
        /* The last leaver may be inside the free at this very moment: the entry is not EMPTY until it has finished, and
         * it has nobody inside. Only the context that takes the claim frees the module. */
        bool took  = (!gone && clear && teardown_claim_locked(entry));
        xSemaphoreGive(s_mutex);

        if (gone) {
            return true;    /* the last leaver already finished the job */
        }
        if (clear) {
            return !took;   /* nobody left inside - caller frees it now, unless the last leaver took the claim first */
        }
    }

    /*
     * The wait ran out. Whoever is still inside was asked to leave and did not,
     * so stop the child tasks by force and reclaim everything. Leaving the
     * module in memory would not be isolation - it would still hold IRAM and
     * one of eight registry slots long after being told to go.
     */
    int killed = kill_children(entry, name, gen);
    if (killed > 0) {
        ESP_LOGW(TAG, "'%s' did not answer should_exit() in %u ms - "
                      "%d child task(s) force-deleted",
                 name, (unsigned)ESPM_TEARDOWN_WAIT_MS, killed);
    }

    /*
     * One hold decides everything that follows: whether the slot is still this module's, whether anybody is inside, who frees
     * it, and whether it is given up. Still borrowed by something that is not a child task - in practice the dispatcher, stuck
     * inside one of this module's command handlers - means the memory is deliberately not reclaimed: killing the dispatcher
     * would take the whole command channel down with it. The module is marked so the leak is visible in mod_list rather than
     * silent, and so a second teardown attempt does not pay the full wait again for nothing. It used to be marked in a second
     * hold, after this one had been released: a context that left in between could free the module, and the mark then landed on
     * a slot that was empty or already somebody else's.
     */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (slot_changed_locked(entry, gen)) {
        xSemaphoreGive(s_mutex);
        return true;        /* freed while the children were being deleted, and perhaps filled again */
    }
    n = entry->in_use;
    bool took_now = (n == 0 && teardown_claim_locked(entry));
    if (!took_now && module_in_a_call_locked(entry)) {
        /* A task of the module is inside a protected call: kill_children turned a child away, or the main task entered one meanwhile. The
         * module is neither orphaned nor freed; the task ends when it leaves because the module is dying, and that completes the teardown. */
        module_going_down_locked(entry);
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "'%s' has a task inside a call that must not be interrupted - the teardown resumes when it leaves", name);
        return true;
    }
    if (n != 0) {
        entry->state = ESPM_STATE_ORPHANED;
        /* Stays dying: nothing more is waited for HERE, but the context that is inside (a command handler of the worker, 10 s of flood) leaves
         * one day, and the last one out frees the module (espm_registry_leave needs dying). With dying cleared the module stayed listed for
         * good after its handler returned, until a second mod_stop. */
        refresh_any_dying_locked();
    }
    xSemaphoreGive(s_mutex);

    if (n == 0) {
        return !took_now;   /* clear now - caller frees the module normally, unless another context took the claim */
    }

    ESP_LOGE(TAG, "'%s' ORPHANED - %d non-task context(s) still inside after "
                  "%u ms. Memory not reclaimed; slot lost until reboot.",
             name, n, (unsigned)ESPM_TEARDOWN_WAIT_MS);
    return true;
}

/* ── Find empty slot (caller must hold mutex) ───────────── */
static espm_registry_entry_t *find_empty_locked(void)
{
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (s_entries[i].state == ESPM_STATE_EMPTY) {
            return &s_entries[i];
        }
    }
    return NULL;
}

/* ── Resource tracking ──────────────────────────────────── */

void espm_registry_resource_set(TaskHandle_t task, uint32_t flags)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    /* Resolve via the owner, not a bare task==main-task match: a resource is
     * often acquired from a child task (e.g. ble_controller_init runs in
     * mod_ble's scan task, not its main task). Matching only the main task left
     * the flag unset, so the controller was never auto-cleaned on unload. */
    espm_registry_entry_t *entry = find_owner_of_task_locked(task);
    if (entry) entry->resources |= flags;
    xSemaphoreGive(s_mutex);
}

void espm_registry_resource_clear(TaskHandle_t task, uint32_t flags)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = find_owner_of_task_locked(task);
    if (entry) entry->resources &= ~flags;
    xSemaphoreGive(s_mutex);
}

/* Caller holds s_mutex (it reads entry->wd_handle). True when the module's watchdog has given up on it: the slot expired and the kill callback
 * has not finished, so the module is going to be taken down once the grace window is over. The watchdog marks the slot before it notifies the
 * task, so a task woken by the notification already sees it. */
static bool watchdog_gave_up_on(const espm_registry_entry_t *entry)
{
    return entry->wd_handle >= 0 && espm_watchdog_expired(entry->wd_handle);
}

/*
 * Same resolution pattern as espm_registry_resource_set/clear above: the
 * caller (wrap_task_notify_wait, espm_syscall.c) passes its own task handle,
 * we resolve the owning registry entry under the mutex and set the flag.
 * task_notify_wait() runs on the module's own main task (entry->task
 * directly, not a borrowed/child task), but going through
 * find_owner_of_task_locked() keeps this consistent with the rest of the
 * file and costs nothing extra.
 */
void espm_registry_mark_stop_consumed(TaskHandle_t task)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = find_owner_of_task_locked(task);
    /* Never infer "stop" from a non-zero return alone: require the main task
     * (not a child/borrower) AND a stop really requested by unload. A spurious
     * or foreign notification must leave the normal wait path untouched. */
    if (entry && entry->task == task && (entry->stop_requested || watchdog_gave_up_on(entry)))
        entry->stop_consumed = true;
    xSemaphoreGive(s_mutex);
}

bool espm_registry_bus_held(int type, int index)
{
    if (type < 0 || type >= ESPM_BUS_TYPE_COUNT ||
        index < 0 || index >= ESPM_BUS_INDEX_MAX) return false;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    bool held = entry && !entry->dying &&
                s_bus.owner[type][index] == (uint8_t)((entry - s_entries) + 1);
    xSemaphoreGive(s_mutex);
    return held;
}

void espm_registry_bus_release(int type, int index)
{
    if (type < 0 || type >= ESPM_BUS_TYPE_COUNT ||
        index < 0 || index >= ESPM_BUS_INDEX_MAX) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    if (entry && s_bus.owner[type][index] == (uint8_t)((entry - s_entries) + 1))
        s_bus.owner[type][index] = 0;
    xSemaphoreGive(s_mutex);
}

/* Claim a bus for the module the calling task belongs to. Unattributable
 * callers are refused: a claim with no owner could never be released. */
int espm_registry_bus_claim(int type, int index, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    int rc;
    if (!entry || entry->dying) {
        rc = -EPERM;
    } else if (type < 0 || type >= ESPM_BUS_TYPE_COUNT ||
               index < 0 || index >= ESPM_BUS_INDEX_MAX) {
        rc = -EINVAL;
    } else {
        uint8_t me  = (uint8_t)((entry - s_entries) + 1);
        uint8_t cur = s_bus.owner[type][index];
        TaskHandle_t self = xTaskGetCurrentTaskHandle();
        if (cur == ESPM_BUS_DIRTY && entry->borrower == self && entry->task != self) {
            /* the driver removal below blocks (portMAX_DELAY on the
             * driver's own lock). It must NEVER run on the dispatcher. A
             * command handler runs on the borrowed dispatcher task
             * (entry->borrower == self); a wedged bus there would freeze the
             * whole fleet. Refuse with -EAGAIN so the module retries the claim
             * from its own task, where a wedged bus can only hang that module
             * (recoverable by its watchdog). The bus stays DIRTY. */
            rc = -EAGAIN;
        } else if (cur == ESPM_BUS_DIRTY) {
            /* DIRTY -> (driver removed) -> HELD(me). The removal blocks, so
             * not under s_mutex (the panic trampoline takes it). Park the bus
             * as QUARANTINED meanwhile: a concurrent claimer gets -EBUSY, and
             * a failed removal simply leaves it there until reboot. */
            s_bus.owner[type][index] = ESPM_BUS_QUARANTINED;
            xSemaphoreGive(s_mutex);
            int drc = espm_bus_driver_delete(type, index);
            xSemaphoreTake(s_mutex, portMAX_DELAY);
            if (drc != 0) {
                ESP_LOGE(TAG, "bus %d/%d: driver removal failed (%d), quarantined",
                         type, index, drc);
                rc = -EBUSY;
            } else if (entry->dying || entry->state == ESPM_STATE_EMPTY) {
                s_bus.owner[type][index] = 0;   /* driver gone, module died meanwhile */
                rc = -EPERM;
            } else {
                s_bus.owner[type][index] = me;
                *fresh = true;
                rc = 0;
            }
        } else {
            rc = espm_bus_claim(&s_bus, type, index, me);
            *fresh = (rc == 0 && cur == 0);
        }
    }
    xSemaphoreGive(s_mutex);
    return rc;
}

/* Clean unload (dispatcher): every bus the module holds goes HELD -> DIRTY,
 * table only. NEVER a driver removal here: uart/i2c_driver_delete and
 * spi_bus_free take the driver's own lock with portMAX_DELAY, and a task
 * force-killed by the watchdog on a wedged bus can have left it taken. On the
 * dispatcher, which serves the whole fleet, that would freeze the device until
 * reset. The driver is removed at the NEXT CLAIM instead, on the claiming
 * module's task, bounded by that module's own watchdog: a wedged bus can then
 * only hang its claimer, which is recoverable. Accepted cost: a cleanly
 * unloaded bus keeps its driver installed (heap, pins, RX ring) until it is
 * claimed again, bounded to one driver per bus. */
static void _release_buses_clean(espm_registry_entry_t *entry)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_bus_dirty_owner(&s_bus, (uint8_t)((entry - s_entries) + 1));
    xSemaphoreGive(s_mutex);
}

static void _cleanup_resources(espm_registry_entry_t *entry)
{
    /* Sockets, mutexes, queues and blocks the module made through the table and still holds: given back here, on the dispatcher, where a close may block. */
    espm_own_release_slot((int)(entry - s_entries));

    if (!entry->resources) return;

    if (entry->resources & ESPM_RES_PROMISC) {
        esp_wifi_set_promiscuous(false);
        ESP_LOGI(TAG, "'%s' auto-cleanup: promisc stopped", entry->name);
    }
    if (entry->resources & ESPM_RES_AP) {
        esp_wifi_set_mode(WIFI_MODE_STA);
        ESP_LOGI(TAG, "'%s' auto-cleanup: AP stopped", entry->name);
    }
    if (entry->resources & ESPM_RES_BLE) {
        /* Reclaims the ~40 KB the controller holds. Pure teardown, no registry
         * touch - we clear the flag below ourselves. Safe here: _cleanup_resources
         * runs only from espm_registry_unload (dispatcher context), which can
         * block; never from the panic path. */
        espm_ble_force_shutdown();
        ESP_LOGI(TAG, "'%s' auto-cleanup: BLE controller stopped", entry->name);
    }
    if (entry->resources & ESPM_RES_USB) {
        /* Reclaims the ~40 KB TinyUSB holds. Pure teardown, no registry
         * touch - we clear the flag below ourselves. Safe here: _cleanup_resources
         * runs only from espm_registry_unload (dispatcher context), which can
         * block; never from the panic path. */
        if (espm_usb_force_shutdown) {
            espm_usb_force_shutdown();
        }
        ESP_LOGI(TAG, "'%s' auto-cleanup: USB device stack stopped", entry->name);
    }

    /* Bits 4-14 (ESPM_RES_UART .. ESPM_RES_CAMERA) free nothing here, they are only cleared below. What a module holds
     * of a bus or a signal is in the bus table, not in these bits: it goes HELD -> DIRTY when the module is freed, and
     * the driver is removed at the next claim, on the claimer's task (see _release_buses_clean for why not on this one). */
    entry->resources = 0;

    /* Let the WiFi event loop process the cleanup events before PSRAM is freed */
    vTaskDelay(pdMS_TO_TICKS(ESPM_CLEANUP_SETTLE_MS));
}

/* ── Public API ─────────────────────────────────────────── */

espm_err_t espm_registry_init(void)
{
    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) {
        ESP_LOGE(TAG, "failed to create mutex");
        return ESPM_ERR_ALLOC;
    }
    memset(s_entries, 0, sizeof(s_entries));
    memset(s_teardown_claimed, 0, sizeof(s_teardown_claimed));
    memset(s_busy_stop, 0, sizeof(s_busy_stop));
    memset(s_busy_posted, 0, sizeof(s_busy_posted));
    memset(s_busy_asked, 0, sizeof(s_busy_asked));
    memset(s_slot_gen, 0, sizeof(s_slot_gen));
    memset(s_loading, 0, sizeof(s_loading));
    memset(s_loader, 0, sizeof(s_loader));
    memset(&s_bus, 0, sizeof(s_bus));

    espm_err_t err = espm_syscall_init(&s_sys);
    if (err != ESPM_OK) {
        ESP_LOGE(TAG, "syscall init failed: %d", err);
        return err;
    }

    /* Start watchdog daemon (priority 8, any core) */
    espm_err_t wderr = espm_watchdog_start(8, ESPM_CORE_ANY);
    if (wderr != ESPM_OK) {
        ESP_LOGW(TAG, "watchdog start failed: %d (modules will load without WDT)", wderr);
    }

    /* Wire watchdog kill → registry cleanup via signature adapter */
    espm_watchdog_set_kill_cb(wdt_kill_adapter);

    /* The task that ends what the exception trampolines park. Before the hooks: a fault with nobody to end it would park its task for good. */
    espm_err_t rperr = espm_registry_reaper_start();
    if (rperr != ESPM_OK) {
        ESP_LOGE(TAG, "espm_reap did not start: %d", rperr);
        return rperr;
    }

    /* P2a: install module-aware exception handlers on all cores */
    espm_panic_init();

    ESP_LOGI(TAG, "registry initialized (%d slots)", ESPM_REGISTRY_MAX);
    return ESPM_OK;
}

/* The loader's two looks at the slot it reserved. In the part of a load that precedes the creation of the task nothing else can free the
 * slot (s_loading makes espm_registry_unload refuse it, and no module code runs yet), so these hold; they stay because a write into a slot
 * that is no longer the loader's is the worst thing this function can do, and the check is one lock. */
static bool loader_owns_slot(espm_registry_entry_t *entry, uint32_t gen)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    bool mine = !slot_changed_locked(entry, gen);
    xSemaphoreGive(s_mutex);
    return mine;
}

/* Caller holds s_mutex. The calling task takes itself out of the cell of a slot in s_loader, if it is the one in it. Only its own: the slot may have been freed
 * while the loader waited (the module was killed during its INIT) and taken by another loader, whose registration is not this one's to remove. */
static void loader_deregister_locked(const espm_registry_entry_t *entry)
{
    TaskHandle_t *cell = &s_loader[entry - s_entries];
    if (*cell == xTaskGetCurrentTaskHandle()) {
        *cell = NULL;
    }
}

/* Give back a slot the loader reserved and could not fill, if it is still the loader's. */
static void loader_abandon_slot(espm_registry_entry_t *entry, uint32_t gen)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    loader_deregister_locked(entry);        /* the task was not created, or not started: nobody is left to wake this task */
    if (!slot_changed_locked(entry, gen)) {
        memset(entry, 0, sizeof(*entry));
        s_loading[entry - s_entries] = false;
    }
    xSemaphoreGive(s_mutex);
}

/* A module's NVS namespace is its name. Names that are another subsystem's
 * namespace (persisted-module store, encrypted config, WiFi and PHY calibration)
 * or a key shape of the persisted-module store ("<x>_c", "<x>_t", the index) are
 * refused, so a module can neither read nor erase them. */
static bool name_is_reserved(const char *name)
{
    static const char *const fixed[] = { "espm", "espm_idx", "espilon-cfg", "phy" };
    for (size_t i = 0; i < sizeof(fixed) / sizeof(fixed[0]); i++) {
        if (strcmp(name, fixed[i]) == 0) return true;
    }
    if (strncmp(name, "nvs.", 4) == 0) return true;
    size_t len = strlen(name);
    return len >= 2 && name[len - 2] == '_' && (name[len - 1] == 'c' || name[len - 1] == 't');
}

espm_err_t espm_registry_load(const espm_load_config_t *config)
{
    if (!config || !config->name || !config->data || config->data_size == 0) {
        return ESPM_ERR_INVALID;
    }

    /* The name is stored in ESPM_NAME_MAX - 1 characters and compared in full:
     * a longer one would load twice and never be found again. */
    if (strnlen(config->name, ESPM_NAME_MAX) >= ESPM_NAME_MAX) {
        ESP_LOGE(TAG, "module name longer than %d characters refused", ESPM_NAME_MAX - 1);
        return ESPM_ERR_INVALID;
    }
    if (name_is_reserved(config->name)) {
        ESP_LOGE(TAG, "module name '%s' is reserved", config->name);
        return ESPM_ERR_INVALID;
    }

    /* core_id reaches xTaskCreatePinnedToCore below, whose configASSERT
     * accepts only a core the chip has or tskNO_AFFINITY, and aborts otherwise: a
     * typing mistake in `mod_load <name> <core>` rebooted the board. Checked here,
     * before a slot is touched, so the persistent autoload is covered as well as
     * the operator command. */
    if (config->core_id != ESPM_CORE_ANY &&
        (config->core_id < 0 || config->core_id >= (int)portNUM_PROCESSORS)) {
        ESP_LOGE(TAG, "'%s' core_id %d invalid (this chip has %d core(s))",
                 config->name, config->core_id, (int)portNUM_PROCESSORS);
        return ESPM_ERR_INVALID;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    /* (a) Check name uniqueness, find empty slot */
    if (find_entry_locked(config->name)) {
        ESP_LOGE(TAG, "module '%s' already loaded", config->name);
        xSemaphoreGive(s_mutex);
        return ESPM_ERR_REGISTRY;
    }

    espm_registry_entry_t *entry = find_empty_locked();
    if (!entry) {
        ESP_LOGE(TAG, "registry full");
        xSemaphoreGive(s_mutex);
        return ESPM_ERR_REGISTRY;
    }

    /* Reserve the slot. It changes hands here, whatever emptied it before: see s_slot_gen. */
    s_slot_gen[entry - s_entries]++;
    uint32_t gen = s_slot_gen[entry - s_entries];       /* the loader's identity of the slot, see s_loading */
    s_loading[entry - s_entries] = true;
    entry->state = ESPM_STATE_LOADED;
    strncpy(entry->name, config->name, ESPM_NAME_MAX - 1);
    entry->name[ESPM_NAME_MAX - 1] = '\0';
    entry->core_id = config->core_id;

    xSemaphoreGive(s_mutex);

    /* (b) Verify signature if requested - blob format: [32B HMAC][ELF] */
    const void *elf_data  = config->data;
    size_t      elf_size  = config->data_size;

    if (config->verify) {
        espm_err_t verr = espm_verify_blob(config->data, config->data_size,
                                           &elf_data, &elf_size);
        if (verr != ESPM_OK) {
            ESP_LOGE(TAG, "'%s' signature verification failed", config->name);
            loader_abandon_slot(entry, gen);
            return ESPM_ERR_SIGNATURE;
        }
    }

    /* (c) Validate ELF */
    espm_err_t err = espm_validate(elf_data, elf_size);
    if (err != ESPM_OK) {
        ESP_LOGE(TAG, "'%s' ELF validation failed: %d", config->name, err);
        loader_abandon_slot(entry, gen);
        return err;
    }

    /* (d) Load ELF */
    err = espm_load(elf_data, elf_size, s_resolver, &entry->module);
    if (err != ESPM_OK) {
        ESP_LOGE(TAG, "'%s' ELF load failed: %d", config->name, err);
        loader_abandon_slot(entry, gen);
        return err;
    }

    /* (e) Create task pinned to core */
    espm_task_arg_t *targ = malloc(sizeof(espm_task_arg_t));
    if (!targ) {
        ESP_LOGE(TAG, "'%s' task arg alloc failed", config->name);
        if (loader_owns_slot(entry, gen)) espm_unload(&entry->module);
        loader_abandon_slot(entry, gen);
        return ESPM_ERR_ALLOC;
    }
    targ->entry         = entry;
    targ->exec_arg      = config->exec_arg;
    targ->wd_timeout_ms = config->timeout_ms;

    uint32_t stack = config->stack_size ? config->stack_size : 4096;
    if (stack < ESPM_TASK_STACK_MIN) stack = ESPM_TASK_STACK_MIN;
    /* The main task is held to the same ceiling as the tasks it makes (CONFIG_ESPM_MODULE_TASK_PRIO_MAX, espm_registry.h): a request above it is lowered, not
     * refused, and the default - 0, or anything that is not a priority - is the ceiling itself. A main task at 5 ran above the firmware's control tasks,
     * and a loop in it starved the channel that stops it. */
    _Static_assert(ESPM_MODULE_TASK_PRIO_MAX >= 1 && ESPM_MODULE_TASK_PRIO_MAX < 8,
                   "the ceiling of module task priorities stays below the watchdog's and espm_reap's (8)");
    const UBaseType_t prio = (config->priority > 0 && config->priority < ESPM_MODULE_TASK_PRIO_MAX)
                                 ? (UBaseType_t)config->priority : (UBaseType_t)ESPM_MODULE_TASK_PRIO_MAX;

    /* (f) Init before task starts - avoids SMP race where task runs on CPU1
     * and sets entry->wd_handle before CPU0 reaches this line. */
    entry->wd_handle = -1;

    /* The loader registers itself, under the registry's lock, for the module's task to wake it when INIT ends: before the task exists, since on a single core it
     * runs INIT as soon as it is created. It takes itself out in the hold that follows its wait (loader_deregister_locked). */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_loader[entry - s_entries] = xTaskGetCurrentTaskHandle();
    xSemaphoreGive(s_mutex);

    BaseType_t ret = xTaskCreatePinnedToCore(
        espm_module_task,
        config->name,
        stack,
        targ,
        prio,
        &entry->task,
        config->core_id == ESPM_CORE_ANY ? tskNO_AFFINITY : config->core_id
    );

    if (ret != pdPASS) {
        ESP_LOGE(TAG, "'%s' task creation failed", config->name);
        free(targ);
        if (loader_owns_slot(entry, gen)) espm_unload(&entry->module);
        loader_abandon_slot(entry, gen);
        return ESPM_ERR_ALLOC;
    }

    /* (g) Wait for ESPM_CMD_INIT to complete before returning.
     * On single-core targets (C6): xTaskNotifyTake blocks this task, the
     * module task gets CPU, runs espm_init (cmd_register calls), then calls
     * xTaskNotifyGive - this task resumes.  msg_result is therefore sent
     * only after all dynamic commands are registered, eliminating the
     * "unknown command" race on single-core RISC-V.
     * The wait is 5 s. An INIT that takes longer ends after this function has returned, and on the firmware after load_task has deleted itself: the module's
     * task wakes only the task that is registered in s_loader, and this task takes itself out of it below, in the hold that follows the wait. */
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000)) == 0) {
        ESP_LOGW(TAG, "'%s' INIT timeout (5s) - commands may not be ready", config->name);
    }
    /* targ is now owned and will be freed by the module task - do not access */

    /* (h) Mark running - only if the task hasn't already self-exited.
     * On a fast module (EXEC returns immediately), the task may have already
     * set state=STOPPED and task=NULL before we reach this point.
     * In that case leave the state as STOPPED; the IRAM is already freed
     * by the task's own cleanup path. */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    loader_deregister_locked(entry);        /* from here on the module's task wakes nobody ... */
    (void)ulTaskNotifyTake(pdTRUE, 0);      /* ... and what it gave between the end of the wait and this hold is dropped, not left for the next wait of this task */
    const bool changed = slot_changed_locked(entry, gen);
    if (changed || entry->dying) {
        /* The module was taken down while it initialised (a fault, or its watchdog). Either the kill path freed it, and the slot may hold
         * another module by now, or somebody was inside it (a borrower, a child) and the free is only deferred to the last one out: the
         * entry is then still here, marked dying. Reporting ESPM_OK for it, and writing a state into the slot, would be the two lies of this
         * function; it refused them for the first case only, while the commit that added the check announces ESPM_ERR_REGISTRY for both.
         * A slot that is still this load's is released from the loader's side: the free that follows belongs to whoever leaves last. */
        if (!changed) s_loading[entry - s_entries] = false;
        xSemaphoreGive(s_mutex);
        ESP_LOGE(TAG, "'%s' was taken down while it initialised", config->name);
        return ESPM_ERR_REGISTRY;
    }
    if (entry->state == ESPM_STATE_LOADED) {
        entry->state = ESPM_STATE_RUNNING;
    }
    s_loading[entry - s_entries] = false;               /* from here mod_stop may stop it */
    xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "'%s' loaded and running on core %d", config->name, config->core_id);
    return ESPM_OK;
}

espm_err_t espm_registry_unload(const char *name)
{
    if (!name) {
        return ESPM_ERR_INVALID;
    }

    /* Every refusal of a stop (no such module, already being freed, still loading) is decided in the hold below, and the USB detach comes
     * only after it: a stop that is refused must not have detached anything. The detach used to run first, on the name alone, so a refused
     * stop could already have cut the USB device. */
    xSemaphoreTake(s_mutex, portMAX_DELAY);

    espm_registry_entry_t *entry = find_entry_locked(name);
    if (!entry) {
        xSemaphoreGive(s_mutex);
        return ESPM_ERR_NOT_FOUND;
    }
    if (s_teardown_claimed[entry - s_entries]) {
        /* Another context - the last leaver, the watchdog or panic path - is freeing this module right now. Stopping
         * it again would free the same text twice, and there is nothing left to stop. */
        uint32_t g = s_slot_gen[entry - s_entries];
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "'%s' is already being freed", name);
        return answer_when_removed(entry, g, ESPM_TEARDOWN_WAIT_MS);
    }

    /* A module that mod_load has not finished with is not stopped (see s_loading). The answer is ESPM_ERR_BUSY: the module is not stopped now
     * and the stop can be asked again once the load is over. It used to be ESPM_ERR_REGISTRY, which an operator could not tell from a
     * registry that is full or a name in use. */
    if (s_loading[entry - s_entries]) {
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "'%s' is still loading - stop refused", name);
        return ESPM_ERR_BUSY;
    }

    /* A task of the module is inside a protected call (a region): the stop is not carried out now. Nothing is done but the request itself, so
     * that the module sees it (should_exit()) as soon as the call returns; the answer is ESPM_ERR_BUSY and the stop is asked again. Before the
     * USB detach, the watchdog and the notification, like the refusal above: a stop that is turned away has no other effect. */
    if (module_in_region_locked(entry)) {
        entry->stop_requested = true;
        if (entry->task != NULL && !s_busy_stop[entry - s_entries]) {    /* the stop stays asked for: see s_busy_stop */
            s_busy_stop[entry - s_entries] = true;
            s_busy_posted[entry - s_entries] = false;
            s_busy_asked[entry - s_entries] = false;
            s_busy_gen[entry - s_entries] = s_slot_gen[entry - s_entries];
        }
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "'%s' is inside a call that must not be interrupted - stop pending, it is carried out when the call returns", name);
        return ESPM_ERR_BUSY;
    }

    s_busy_stop[entry - s_entries] = false;         /* this stop is carried out now: nothing is left pending from a BUSY */
    s_busy_posted[entry - s_entries] = false;
    s_busy_asked[entry - s_entries] = false;
    TaskHandle_t task      = entry->task;
    int          wd_handle = entry->wd_handle;
    uint32_t     gen       = s_slot_gen[entry - s_entries];   /* the module this stop is about, for _defer_if_borrowed */
    entry->wd_handle = -1;   /* released here and never again, whoever stops the module next */

    xSemaphoreGive(s_mutex);

    /* USB detach: EAGER, ahead of the wait for the task and of _defer_if_borrowed (see espm_usb_detach_on_teardown above), and only now that
     * the stop is decided. The hook acts on the name and the lock is given before it runs, as it always was: a stop and a load of the same
     * name that complete in this gap can still make it cut the device of the new module (the kill path closes that gap with a count in
     * in_use, this path does not). */
    if (espm_usb_detach_on_teardown) {
        espm_usb_detach_on_teardown(name);
    }

    /* Unregister watchdog first - prevents it from killing the task
     * between here and xTaskNotifyGive (which would make the handle stale). */
    if (wd_handle >= 0) {
        espm_watchdog_unregister(wd_handle);
    }

    /*
     * Read the task, flag the stop and notify it in ONE hold of s_mutex. The watchdog or the panic path may have taken the module
     * over and deleted its task before we got here; entry->task is cleared under s_mutex in the same hold as every delete (and by
     * the task itself before it leaves), so a handle seen under the lock is a task that is still there. The notification used to be
     * sent after the lock was given, on a handle read earlier: a delete in between made it a notification to a freed TCB.
     */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    task = slot_changed_locked(entry, gen) ? NULL : entry->task;
    if (task) {
        entry->stop_requested = true;   /* before the give, see stop_consumed */
        xTaskNotifyGive(task);
    }
    xSemaphoreGive(s_mutex);

    if (task) {
        /* Give the task time to leave by itself, looking at the entry every ESPM_STOP_POLL_MS: it clears entry->task under the lock
         * just before it ends, after its STOP. A task that is already gone, or a slot that changed hands, ends the wait. */
        TickType_t step = pdMS_TO_TICKS(ESPM_STOP_POLL_MS);
        if (step == 0) step = 1;
        bool left = false;
        for (uint32_t waited = 0; !left && waited < ESPM_STOP_WAIT_MS; waited += ESPM_STOP_POLL_MS) {
            vTaskDelay(step);
            xSemaphoreTake(s_mutex, portMAX_DELAY);
            left = slot_changed_locked(entry, gen) || entry->task != task;
            xSemaphoreGive(s_mutex);
        }

        if (!left) {
            ESP_LOGW(TAG, "'%s' task did not exit, force deleting", name);
            /* Looks again under the lock: the task may have left in between, be inside a region, or have faulted just now and not be parked yet. In that last
             * case a delete that gets there first is followed by the suspend of a deleted task, so the delete waits for the few ticks the trampoline needs. If the task
             * never gets parked, espm_reap holds its case and takes the module over: this stop has done what it could. */
            main_delete_t found = delete_main_task(entry, task, gen);
            const TickType_t parked_since = xTaskGetTickCount();
            while (found == MAIN_PARKING && (TickType_t)(xTaskGetTickCount() - parked_since) < pdMS_TO_TICKS(ESPM_REAP_WAIT_MS)) {
                vTaskDelay(step);
                found = delete_main_task(entry, task, gen);
            }
            if (found == MAIN_PARKING) {
                ESP_LOGW(TAG, "'%s' main task faulted and is not parked yet - espm_reap takes the module over", name);
                return answer_when_removed(entry, gen, ESPM_TEARDOWN_WAIT_MS);
            }
        }
    }

    /* One hold: does the slot still hold the module this stop is about? Everything below that acts BY NAME - dropping the commands - reaches
     * whichever module holds the name now. This call has slept since it looked at the slot (the wait for the task, up to 500 ms): a fault or a
     * watchdog expiry in that time frees the module, and another mod_load can take the slot under the same name, whose commands the host's
     * command registry then drops at the request of a stop that was never meant for it. So the commands are dropped only if the
     * slot is still this module's, and the same hold counts this call among the contexts inside it, as the kill path does for its own work by
     * name: the module cannot be freed, nor the name reused, until the commands are gone.
     *
     * The same hold decides what is left of the main task. It can still be there only if the force delete above did not delete it: it entered a protected call
     * during the wait and is inside, or it faulted just now and is not parked yet. Either way the stop has acted already (the USB detach, the watchdog slot, the
     * notification) and that cannot be undone, so it does not answer ESPM_ERR_BUSY here: a refusal that had acted left a module that was alive, unwatched and without its
     * USB device. The stop is carried through as far as it can go: the module is marked dying and the answer is ESPM_OK. The task ends when it leaves the call
     * (espm_registry_region_leave), or espm_reap ends it once it is parked, and either takes the module over and frees it. A task that is outside any call by now, having
     * left it between the delete that was turned away and this hold, is deleted here, in this hold: the module is not freed under a main task that is still there. */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    const bool same = !slot_changed_locked(entry, gen);
    bool deferred = false;
    if (same && entry->task != NULL) {
        if (region_of_task_locked(entry->task) != NULL || task_is_parking_locked(entry->task)) {
            module_going_down_locked(entry);
            deferred = true;
        } else if (delete_module_task_locked(entry->task)) {
            entry->task = NULL;
        }
    }
    if (same && !deferred) {
        entry->in_use++;                            /* given back just below, before _defer_if_borrowed looks at the count */
    }
    xSemaphoreGive(s_mutex);
    if (deferred) {
        ESP_LOGW(TAG, "'%s' main task is inside a call that must not be interrupted, or not parked yet - the stop completes when it can", name);
        return answer_when_removed(entry, gen, ESPM_TEARDOWN_WAIT_MS);
    }

    if (same) {
        /* Drop the module's commands before its memory goes away */
        if (espilon_cmd_unregister_by_module) {
            espilon_cmd_unregister_by_module(name);
        }
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        if (entry->in_use > 0) entry->in_use--;
        xSemaphoreGive(s_mutex);
    }

    if (_defer_if_borrowed(entry, name, gen)) {
        return answer_when_removed(entry, gen, 0);   /* the last leaver frees it, or another context took it: OK only if it is gone (the wait was made above) */
    }

    /* Auto-cleanup any WiFi/BLE resources the module left open. Placed AFTER
     * _defer_if_borrowed returns false, which guarantees every task of this
     * module - main AND children - has left or been force-deleted: tearing the
     * BLE controller down here can no longer race a child still inside NimBLE
     * (the use-after-free / RISC-V reboot that doing it earlier exposed). Runs
     * on the dispatcher, where blocking is safe - never in _finish_teardown,
     * which also executes on the panic path. Was previously force-delete-only,
     * so a clean mod_stop leaked promisc/AP and the BLE controller's ~40 KB.
     * Residual leak on the deferred/orphaned paths is accepted. */
    _cleanup_resources(entry);
    _release_buses_clean(entry);

    _finish_teardown(entry);

    ESP_LOGI(TAG, "'%s' unloaded", name);
    return ESPM_OK;
}

/* ── Child task ownership ─────────────────────────────────────────────────
 *
 * Maps a FreeRTOS task handle to the module that created it. Bounded,
 * statically allocated and shared by every loaded module. A task that does not
 * fit is not created: the teardown waits for, and stops, only the children it
 * has recorded, so a child it does not know would go on running in text the
 * teardown has just freed. task_create() reports that refusal as -1.
 */
#define ESPM_MAX_CHILDREN 16
_Static_assert(ESPM_REGION_SLOTS >= ESPM_REGISTRY_MAX + ESPM_MAX_CHILDREN + 1,
               "a region per main task, per child and for the lent worker must fit the table of regions");

typedef struct {
    TaskHandle_t handle;                 /* NULL = free slot */
    char         owner[ESPM_NAME_MAX];
} espm_child_t;

static espm_child_t s_children[ESPM_MAX_CHILDREN];

/*
 * True while at least one module is being torn down.
 *
 * espm_child_should_stop() runs inside delay_ms, which every module calls
 * constantly - taking the registry mutex there would put a contention point on
 * the hottest path in the system, for a condition that is false almost always.
 * This flag is the lock-free fast path: a plain volatile read, and the real
 * check only happens during the rare moments a teardown is in flight.
 *
 * Racing on it is harmless. A stale false means one more loop iteration before
 * the task notices, which the teardown wait absorbs. A stale true costs one
 * needless locked lookup.
 */
static volatile bool s_any_dying;

/* Caller holds s_mutex. */
static void refresh_any_dying_locked(void)
{
    bool any = false;
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (s_entries[i].state != ESPM_STATE_EMPTY && s_entries[i].dying) {
            any = true;
            break;
        }
    }
    s_any_dying = any;
}

/* Caller holds s_mutex. Which module does the running task belong to?
 *
 * Three ways a task can belong to a module, checked in this order:
 *   1. it IS the module's main task
 *   2. it is the task currently borrowing the module: the command worker inside one of the module's handlers
 *      (this is the arp_listen case: task_create called from a command), or the dispatcher between its
 *      accepting a command and the worker starting it
 *   3. it is a child we already know about - which also makes a grandchild
 *      resolve to the same module, at any depth, with no extra plumbing
 */
/* Resolve the module a task belongs to: its main task, the dispatcher currently
 * borrowing it, or any child (grandchild) it spawned. Caller holds s_mutex. */
static espm_registry_entry_t *find_owner_of_task_locked(TaskHandle_t task)
{
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (s_entries[i].state == ESPM_STATE_EMPTY) continue;
        if (s_entries[i].task == task || s_entries[i].borrower == task) {
            return &s_entries[i];
        }
    }
    for (int i = 0; i < ESPM_MAX_CHILDREN; i++) {
        if (s_children[i].handle == task) {
            return find_entry_locked(s_children[i].owner);
        }
    }
    return NULL;
}

static espm_registry_entry_t *owner_of_current_locked(void)
{
    return find_owner_of_task_locked(xTaskGetCurrentTaskHandle());
}

/* The registration name of the module the calling task belongs to, for the calls that act as that module without being handed
 * its name (nvs_set, nvs_get, nvs_del). It is resolved by owner_of_current_locked(), under the same lock, as task_create resolves
 * it, so the two cannot disagree about who the caller is. A module that is being stopped still answers: its stop handler may
 * still use its store. */
bool espm_registry_current_owner(char out[ESPM_NAME_MAX])
{
    bool found = false;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    if (entry) {
        strlcpy(out, entry->name, ESPM_NAME_MAX);
        found = true;
    }
    xSemaphoreGive(s_mutex);
    return found;
}

/* Caller holds s_mutex. Index of a free slot of the child table, or -1 when it is full. */
static int child_slot_free_locked(void)
{
    for (int i = 0; i < ESPM_MAX_CHILDREN; i++) {
        if (s_children[i].handle == NULL) return i;
    }
    return -1;
}

/* Caller holds s_mutex. Record `child` in the free slot `slot` as a child task of `entry`. */
static void child_record_locked(int slot, espm_registry_entry_t *entry, TaskHandle_t child)
{
    s_children[slot].handle = child;
    strlcpy(s_children[slot].owner, entry->name, ESPM_NAME_MAX);
    entry->in_use++;   /* released by espm_registry_child_exit */
}

/*
 * Create a child task and record it under ONE hold of the registry lock.
 *
 * Every way a child leaves goes through espm_registry_child_release(), whose
 * first act is to take s_mutex. Held across both the creation and the record, a
 * child that preempts its creator (higher priority on a single core, or started
 * at once on the other core) blocks there until its record exists, then finds it
 * and releases it. Before, the creator recorded the handle AFTER xTaskCreate: a
 * child that had already run to task_exit() found nothing to release, and was
 * then recorded as a live child for ever. mod_stop waited 500 ms for it and
 * force-deleted a handle that, by then, was a freed TCB or an unrelated task.
 *
 * The handle is kept (and recorded) so the teardown can find the child: it used
 * to be discarded, which is why the registry once freed module text from under
 * running children. Holding the lock across xTaskCreate is safe: the call
 * allocates and may switch to the child, but waits for nothing else, and the
 * child's first registry call blocks on the lock with priority inheritance.
 *
 * Everything that can refuse is decided BEFORE xTaskCreate, under that same hold
 * of the lock, so the record that follows cannot fail. The caller must belong to
 * a loaded module, that module must not be dying, and the child table must have
 * a free slot; otherwise nothing is created and pdFAIL comes back. A task created
 * anyway and left unrecorded is the one thing the teardown cannot see: it waits
 * for and stops only recorded children, frees the module text, and the unrecorded
 * task then runs into freed memory and takes the whole board down.
 */
BaseType_t espm_registry_child_create(TaskFunction_t fn, const char *name,
                                      uint32_t stack_bytes, void *arg,
                                      UBaseType_t priority)
{
    TaskHandle_t child = NULL;
    BaseType_t   ret   = pdFAIL;
    int          slot  = -1;

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    espm_registry_entry_t *entry = owner_of_current_locked();
    if (!entry) {
        ESP_LOGW(TAG, "task_create refused: the caller belongs to no loaded module");
    } else if (entry->dying) {
        ESP_LOGW(TAG, "task_create refused: '%s' is being stopped", entry->name);
    } else {
        slot = child_slot_free_locked();
        if (slot < 0) {
            ESP_LOGE(TAG, "task_create refused: '%s' finds all %d child slots taken",
                     entry->name, ESPM_MAX_CHILDREN);
        }
    }

    if (slot >= 0) {
        if (stack_bytes < ESPM_TASK_STACK_MIN) stack_bytes = ESPM_TASK_STACK_MIN;
        ret = xTaskCreate(fn, name, (uint16_t)stack_bytes, arg, priority, &child);
        if (ret == pdPASS) {
            child_record_locked(slot, entry, child);
        }
    }
    xSemaphoreGive(s_mutex);
    return ret;
}

/*
 * Release the calling task's borrow on its module.
 *
 * may_finish decides whether this call is allowed to complete a deferred
 * teardown when it turns out to be the last one inside. The normal exit path
 * says yes. The panic trampoline says no: it runs in the context of the task
 * that just faulted, and completing the teardown there frees the text we are
 * about to return into.
 */
static bool espm_registry_child_release(bool may_finish)
{
    TaskHandle_t me = xTaskGetCurrentTaskHandle();
    char name[ESPM_NAME_MAX] = {0};
    bool finish = false;
    bool was_child = false;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    for (int i = 0; i < ESPM_MAX_CHILDREN; i++) {
        if (s_children[i].handle == me) {
            was_child = true;
            strlcpy(name, s_children[i].owner, ESPM_NAME_MAX);
            s_children[i].handle = NULL;
            s_children[i].owner[0] = '\0';
            region_drop_locked(me);     /* a child that ends has no region: a record left behind would keep its module from ever being freed */

            espm_registry_entry_t *entry = find_entry_locked(name);
            if (entry) {
                if (entry->in_use > 0) entry->in_use--;
                /* The claim is taken only by a call that goes on to use it: one nobody follows up would leave the
                 * module for ever unfreeable. */
                finish = (may_finish && entry->dying && entry->in_use == 0 &&
                          teardown_claim_locked(entry));
            }
            break;
        }
    }
    xSemaphoreGive(s_mutex);

    if (finish) {
        espm_registry_entry_t *entry;
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        entry = find_entry_locked(name);
        xSemaphoreGive(s_mutex);
        if (entry) {
            /* Not on this stack: a child's is the size its module asked for (2048 in mod_childtask), and the free of the module with its
             * logs does not fit there on the S3 (reset 0xc, abort in the stack check, seen with the module text in PSRAM). The claim is
             * held, so nobody else frees the slot meanwhile; espm_reap (ESPM_REAP_STACK) does it. Without a reaper, as before. */
            if (!reaper_finish_later(entry)) {
                ESP_LOGW(TAG, "'%s' last child left - completing deferred unload", name);
                _finish_teardown(entry);
            }
        }
    }
    return was_child;
}

void espm_registry_child_exit(void) { (void)espm_registry_child_release(true); }

bool espm_registry_child_leave(void) { return espm_registry_child_release(true); }

/*
 * Called from every syscall a background loop passes through. Returns true when
 * the calling task belongs to a module that is being torn down, and the caller
 * must not return into module code.
 *
 * This is what makes the mechanism invisible to module authors. A background
 * loop always yields somewhere - delay_ms, task_notify_wait, watchdog_feed -
 * because one that never yields starves the CPU and the watchdog kills it
 * anyway. So the firmware already owns every point where such a loop re-enters
 * module code, and can simply decline to hand control back.
 *
 * The task stops inside a firmware call, holding nothing of the module's.
 */
bool espm_child_should_stop(void)
{
    if (!s_any_dying) return false;      /* lock-free fast path */

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    TaskHandle_t me = xTaskGetCurrentTaskHandle();
    bool child = false;
    if (entry && entry->dying) {
        /* Only child tasks unwind this way. The module's own main task has its
         * own stop path, and the panic-isolation path depends on it. */
        for (int i = 0; i < ESPM_MAX_CHILDREN; i++) {
            if (s_children[i].handle == me) { child = true; break; }
        }
    }
    xSemaphoreGive(s_mutex);
    return child;
}

/* Never returns. */
void espm_child_stop_now(void)
{
    (void)espm_registry_child_release(true);
    vTaskDelete(NULL);
}

/* True once the module is being stopped: `stop_requested` is set by mod_stop in the hold that notifies the task, `dying` by the
 * teardown (a borrower to wait for, the kill path, the claim). The first is read here so that a task polling this call sees the
 * stop while mod_stop is still waiting for it to leave; `dying` is not set then, because it closes espm_registry_enter() to the
 * commands of a module that is still running. A third reason is the watchdog's: from the instant it gives up on the module until the kill
 * callback has finished, the grace window, the answer is true as well, so that a task that polls this call leaves by itself and runs its STOP
 * instead of being deleted at the end of a wait that could not have served it. */
bool espm_registry_should_exit(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    bool dying = (entry != NULL && (entry->dying || entry->stop_requested || watchdog_gave_up_on(entry)));
    xSemaphoreGive(s_mutex);
    return dying;
}

/* Drop every child record belonging to a module. Called once its text is gone
 * so a stale handle cannot be matched against a task id FreeRTOS later reuses.
 * Caller holds s_mutex. */
static void forget_children_locked(const char *name)
{
    for (int i = 0; i < ESPM_MAX_CHILDREN; i++) {
        if (s_children[i].handle && strcmp(s_children[i].owner, name) == 0) {
            s_children[i].handle = NULL;
            s_children[i].owner[0] = '\0';
        }
    }
}

/* Caller holds s_mutex. Delete the child recorded in slot `i` (a child of the module in `entry`) and release its record and its count. False, and
 * nothing done, when the child is inside a protected call: it stays recorded, with its count, and leaves by itself, its module being dying. This
 * is one iteration of kill_children(), and it is what espm_reap does for a child that faulted. */
static bool kill_one_child_locked(espm_registry_entry_t *entry, int i)
{
    if (!delete_module_task_locked(s_children[i].handle)) {
        return false;
    }
    s_children[i].handle = NULL;
    s_children[i].owner[0] = '\0';
    /* The child will never run child_exit now, so release its count here. */
    if (entry->in_use > 0) entry->in_use--;
    return true;
}

/*
 * Stop a module's child tasks the hard way, after asking nicely did not work.
 *
 * Called only once should_exit() has been true for the whole teardown wait and
 * the tasks did not leave. The alternative is keeping the module's memory
 * forever, which is not isolation - the module would still be holding a
 * registry slot and its IRAM long after it was told to go.
 *
 * This takes the same bet the firmware already takes elsewhere: a task deleted
 * mid-operation may leave something it held - an lwIP lock above all - held for
 * good. espm_registry_on_module_killed has been doing exactly this to modules'
 * main tasks since panic isolation shipped, and the panic-isolation path covers it. Refusing the bet
 * for child tasks while taking it for their parents bought nothing but a leak.
 *
 * A well-behaved module never reaches here: it polls should_exit(), returns at
 * a point where it holds nothing, and its task exits on its own terms.
 *
 * Each child is recorded as gone and deleted in the SAME hold of s_mutex (and of the watchdog's, see delete_module_task_locked). It
 * used to be snapshotted under the lock and deleted after it was given, and a child that was inside a section of that lock at that
 * instant (a child polling should_exit() takes it on every call) died holding it. vTaskDelete of another task does not make the CALLER
 * yield, and the child cannot be waiting on anything that this call holds, so the hold cannot deadlock. On two cores it does not end a
 * child that runs on the other core before it returns either: delete_module_task_locked() waits for that, with the locks held.
 */
static int kill_children(espm_registry_entry_t *entry, const char *name, uint32_t gen)
{
    TaskHandle_t me = xTaskGetCurrentTaskHandle();
    int n = 0;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (slot_changed_locked(entry, gen)) {
        /* The module whose children these were is gone, and the slot may hold a new one of the same name: its children are not
         * this call's to delete. */
        xSemaphoreGive(s_mutex);
        return 0;
    }
    for (int i = 0; i < ESPM_MAX_CHILDREN; i++) {
        if (!s_children[i].handle) continue;
        if (strcmp(s_children[i].owner, name) != 0) continue;
        if (s_children[i].handle == me) continue;   /* never delete ourselves */

        /* A child inside a protected call is not deleted: it stays recorded, with its count, and leaves by itself (its module is dying: espm_registry_region_leave). */
        if (!kill_one_child_locked(entry, i)) continue;
        n++;
    }
    xSemaphoreGive(s_mutex);
    return n;
}

bool espm_registry_enter(const char *name)
{
    if (!name) {
        return false;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = find_entry_locked(name);
    bool ok = (entry != NULL && !entry->dying);
    if (ok) {
        entry->in_use++;
        /* The borrower is the task that runs the module's handler: it is what lets task_create resolve that task
         * to the module. The dispatcher accepts a command BEFORE the worker runs it, so it can accept a second
         * command of the same module while the worker is still inside the handler of the first. Re-pointing the
         * borrower at the dispatcher then would turn the first handler into a task that belongs to no module, and
         * task_create would refuse it. So the calling task is posted only when nobody holds the borrow: the
         * worker takes it over with espm_registry_set_borrower(), and it ends with leave() or clear_borrower(). */
        if (entry->borrower == NULL) {
            entry->borrower = xTaskGetCurrentTaskHandle();
        }
    }
    xSemaphoreGive(s_mutex);
    return ok;
}

void espm_registry_set_borrower(const char *name)
{
    if (!name || !name[0]) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = find_entry_locked(name);
    if (entry) entry->borrower = xTaskGetCurrentTaskHandle();
    xSemaphoreGive(s_mutex);
}

void espm_registry_clear_borrower(const char *name)
{
    /* Unconditional, unlike the clearing inside leave(): when a borrowing task
     * is deleted from outside, the leave() that follows runs on the reaper, not
     * on the task that took the borrow, so the conditional form would leave a
     * handle to a deleted task in the registry. FreeRTOS reuses handle values,
     * and ownership resolution compares them - a stale one silently attributes
     * a future task to the wrong module. */
    if (!name || !name[0]) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = find_entry_locked(name);
    if (entry) entry->borrower = NULL;
    xSemaphoreGive(s_mutex);
}

void espm_registry_leave(const char *name)
{
    if (!name) {
        return;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = find_entry_locked(name);
    bool finish = false;
    if (entry) {
        if (entry->in_use > 0) {
            entry->in_use--;
        }
        if (entry->borrower == xTaskGetCurrentTaskHandle()) {
            entry->borrower = NULL;
        }
        /* Dying with nobody inside is not enough to free the module: mod_stop's wait looks at the same two fields,
         * and so may the kill path. The context that takes the claim is the one that frees it. */
        finish = (entry->dying && entry->in_use == 0 && teardown_claim_locked(entry));
    }
    xSemaphoreGive(s_mutex);

    /* Safe to touch entry unlocked: this call holds the claim, so no other
     * context will free or act on this slot, and slots are statically
     * allocated so the pointer itself stays valid. */
    if (finish) {
        ESP_LOGW(TAG, "'%s' last context left - completing deferred unload",
                 name);
        _finish_teardown(entry);
    }
}

/*
 * Called by the watchdog kill callback. The watchdog sends a soft-kill
 * notification then waits 200ms before invoking this callback. A well-behaved
 * module task self-exits during that window (clears entry->task, calls
 * vTaskDelete(NULL)). A hung module (e.g. ut_hang) does not respond - its
 * task is still alive and entry->task is still set.
 *
 * iram_zero must NOT be called while the hung task is still executing
 * from that IRAM region. Force-delete first if entry->task is still set.
 */
void espm_registry_on_module_killed(const char *name, TaskHandle_t task)
{
    module_killed(name, task, -1);   /* the panic path: no expiry, no slot to check */
}

static void log_stale_expiry(const char *name, int expired_slot)
{
    ESP_LOGW(TAG, "watchdog expiry of '%s' (slot %d) is stale: the module was stopped or "
                  "replaced during the grace window, nothing to do", name, expired_slot);
}

/*
 * The body of espm_registry_on_module_killed(), plus the identity check of the
 * watchdog path.
 *
 * expired_slot is the watchdog slot whose expiry raised this call, or -1 when no
 * expiry did. The watchdog waits ESPM_WD_KILL_GRACE_MS between the expiry and this
 * call, and the entry is found by NAME. A mod_stop and a mod_load of the same name
 * inside that window make the name point at a different module, which this call
 * would then kill (task force-deleted, USB detached, entry cleared) while the new
 * module's watchdog slot went on holding the handle of the task just deleted.
 *
 * The entry still belongs to this expiry only if it holds the slot that expired.
 * mod_stop and the panic path release it (wd_handle = -1) the moment they take the
 * module over, a module loaded later holds another one, and the watchdog hands the
 * index to nobody until this call has returned, so a match cannot be a different
 * registration. Anything else is a stale expiry and touches nothing.
 *
 * The check is made once, under the lock the entry is changed under, so that no stop
 * and load can slip in between the look and the kill. The same hold decides who frees
 * the module (see teardown_claim_locked), and keeps the entry where it is while this
 * call acts on the NAME - the USB detach and the drop of the module's commands both
 * take a name and reach whichever module holds it:
 *   - with nobody inside this call takes the claim, so a mod_stop that arrives meanwhile
 *     finds the module taken, a mod_load finds the name in use, and nothing else can free it;
 *   - with someone inside the module is marked dying and this call counts itself among the
 *     contexts inside (in_use) until the work by name is done. The last context out used to
 *     free the module, and the name with it, whenever it happened to leave, including between
 *     the check and the detach, and a mod_load of the same name then took the slot and the
 *     detach cut the USB device of the NEW module. Now whoever is last of {the contexts that
 *     were inside, this call} frees it: if this call is, it does so below; if one of them is,
 *     it does so as it always did, and the name stays in use until it has.
 *
 * The USB detach comes after the check, because it acts on the name alone: made before
 * the check, a stop and a load of the same name could complete in between and the detach
 * cut the USB device of the new module.
 *
 * What is left open: if this call never finishes (the trampoline faults again inside the
 * USB or command hook), the count it holds is never given back and the module is not freed
 * until a mod_stop gives up on it (ORPHANED); the same fault would take the device down
 * anyway. And espm_registry_unload() runs the USB hook by name BEFORE it looks the module
 * up, so a stop that overlaps a kill and a reload of the same name detaches nothing for the
 * new module (espm_usb_force_shutdown still tears the stack down if the module holds it).
 */
static void module_killed(const char *name, TaskHandle_t task, int expired_slot)
{
    if (!name) return;

    /* If the faulting task is one of this module's children, release its count
     * now: the trampoline deletes it on return, so it will never reach
     * task_exit() to release it itself, and the module would stay borrowed
     * forever. No-op when the main task is the one that faulted. */
    /* Release the faulting task's borrow, but do NOT let it complete the
     * teardown: we are on the panic trampoline, running in that task's own
     * context, and _finish_teardown frees the very text we are about to return
     * into. Doing it here rebooted the dual-core esp32 three runs out of three
     * while the single-core C6 survived on timing alone. The free is left to
     * whoever leaves last through the normal path. */
    (void)espm_registry_child_release(false);

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    espm_registry_entry_t *entry = find_entry_locked(name);
    if (!entry) {
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "on_module_killed: '%s' not found", name);
        return;
    }
    if (expired_slot >= 0 && entry->wd_handle != expired_slot) {
        xSemaphoreGive(s_mutex);
        log_stale_expiry(name, expired_slot);
        return;
    }
    if (s_teardown_claimed[entry - s_entries]) {
        /* Another context (the last leaver, a mod_stop) is already freeing this module: it is as good as gone, and
         * taking it over a second time would free the same text twice. */
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "on_module_killed: '%s' is already being freed", name);
        return;
    }

    /* snapshot and clear entry->task under mutex.
     * Only force-delete if we are NOT already running inside that task:
     *   - watchdog path: called from watchdog context, entry->task != current task
     *     -> force-delete the hung module task before iram_zero.
     *   - panic path: called from the exception trampoline (entry->task == current task)
     *     -> skip vTaskDelete here; the trampoline does vTaskDelete(NULL) after we return. */
    TaskHandle_t still_alive = entry->task;
    uint32_t     gen         = s_slot_gen[entry - s_entries];
    if (still_alive == xTaskGetCurrentTaskHandle()) {
        entry->task = NULL;     /* the faulting task: the trampoline deletes it when this call returns */
    }
    /* Any other task stays in entry->task until it is deleted below, in the hold that deletes it: (1) the delete can tell a task that
     * is still there from one that left by itself meanwhile (the task clears the field under s_mutex before it leaves), and
     * (2) the task keeps resolving to its module, so should_exit() sees the `dying` set just under instead of answering false
     * because the task belongs to nobody. */

    /* The module is dead but its buses are NOT released here: a child task may
     * still be mid-transfer on one, and handing it to another module now would
     * interleave the two. They stay HELD(dead module), so a second claimer gets
     * -EBUSY, until _finish_teardown (last borrower gone) marks them DIRTY.
     * Mark the module dying so a surviving child's next transfer fails -EPERM
     * in espm_hw_io_check instead of running on a bus it no longer owns. */
    entry->dying = true;
    refresh_any_dying_locked();

    /* Panic-path half only: snapshot the watchdog handle
     * here, under the same mutex as entry->task above, so it can be
     * unregistered right after we release s_mutex - before the task it was
     * registered for is force-deleted a few lines down. */
    int wd_handle = entry->wd_handle;
    /* from here the slot is no longer this entry's, on both paths below
     * (unregistered just under, or already freed by the watchdog's own expiry).
     * Keeping the index let a later mod_stop of a teardown that was deferred
     * (children still inside) unregister the slot of a module that had been
     * given it in the meantime. */
    entry->wd_handle = -1;

    /* Who frees the module is decided in this same hold (see teardown_claim_locked). With nobody inside, this call takes the
     * claim now: a mod_stop that arrives from here on finds the module taken and leaves it to us, instead of freeing it
     * while we go on. With someone inside, the module is marked dying above, and this call becomes one of the contexts inside:
     * the entry then stays in its slot, with its name, until the work below that acts by name is done. */
    int  n_inside = entry->in_use;
    bool mine     = (n_inside == 0 && teardown_claim_locked(entry));
    if (!mine) {
        entry->in_use++;    /* given back below, by the same call */
    }

    xSemaphoreGive(s_mutex);

    /* USB detach, here and not before the check above: the hook acts on the NAME alone, so it may run only for an expiry known to
     * be the module's own, and only while that module still holds the name. A check made before it left room for a mod_stop and a
     * mod_load of the same name to complete first, and the hook then cut the USB device of the NEW module. The entry is held
     * from the check to the end of this function (the claim, or the count taken above), so the name cannot change hands in
     * between. EAGER all the same - ahead of anything that frees the module, and run whether the free is done here or left to the
     * last leaver. Non-blocking - safe from the panic trampoline (see espm_usb_detach_on_teardown above). */
    if (espm_usb_detach_on_teardown) {
        espm_usb_detach_on_teardown(name);
    }

    /* A module killed by panic isolation (as opposed to
     * its own watchdog expiring) left its watchdog slot active with a task
     * handle about to be force-deleted below; ~30s later the watchdog loop's
     * xTaskNotifyGive() on that stale handle faulted (StoreProhibited,
     * vaddr=0) and rebooted the board. Fix: unregister the slot here.
     *
     * Gated to task == NULL (the panic trampoline - see espm_panic.c, which
     * always calls this function with task=NULL) on purpose: on the
     * watchdog-expiration path (task != NULL, forwarded from
     * wdt_kill_adapter) the watchdog loop has already cleared this exact
     * slot's `active` flag before invoking this callback (espm_watchdog.c),
     * so unregistering it again here would risk clobbering a slot a
     * different module has since re-registered into the same index.
     *
     * Non-blocking from the panic trampoline: espm_watchdog_unregister()
     * takes its own separate mutex (not s_mutex - no lock inversion here)
     * and only flips two plain fields (active/task); no vTaskDelete/Delay,
     * already audited at that call site (see espm_registry_unload() above,
     * which does the same call from the same non-blocking context). */
    if (wd_handle >= 0 && task == NULL) {
        espm_watchdog_unregister(wd_handle);
    }

    bool main_alive = false;        /* the main task could not be deleted now: inside a region, or not parked yet */
    if (still_alive && still_alive != xTaskGetCurrentTaskHandle()) {
        ESP_LOGW(TAG, "'%s' main task still alive after %s, force deleting", name, task ? "the watchdog grace" : "a fault");
        const main_delete_t found = delete_main_task(entry, still_alive, gen);   /* inside a region: turned away; the module is dying, so the task ends when it leaves the call */
        main_alive = (found == MAIN_IN_REGION || found == MAIN_PARKING);
    }

    /* Drop the module's commands before its memory goes away.
     * This is the path that matters most: a module killed by the watchdog or
     * by panic isolation never went through mod_stop, so nothing else
     * unregisters its commands. */
    if (espilon_cmd_unregister_by_module) {
        espilon_cmd_unregister_by_module(name);
    }

    if (main_alive) {
        /* The module is dying and its main task is still there: it is not freed under that task, whoever holds the claim. The result of the delete was ignored here, and a
         * claim granted before the delete freed the module under a task the delete had turned away. The claim taken above is given back (the module stays dying), or the
         * count: the context that deletes the task later - its own case in espm_reap once it is parked, its exit from the call, a mod_stop - takes the module over
         * again and frees it. */
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        if (mine) {
            s_teardown_claimed[entry - s_entries] = false;
        } else if (entry->in_use > 0) {
            entry->in_use--;
        }
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "'%s' main task could not be deleted yet - the takeover resumes when it can", name);
        return;
    }

    if (!mine) {
        /* Someone was inside when the module was taken over. Give back the count taken above: if the others have left meanwhile
         * this call is the last context out and frees the module (the claim decides, as for any last leaver); if not, the last
         * one out does. Either way nothing below looks at the entry again - once the count is given back the slot can be
         * freed, and then loaded again under another module. */
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        if (entry->in_use > 0) entry->in_use--;
        mine = (entry->dying && entry->in_use == 0 && teardown_claim_locked(entry));
        xSemaphoreGive(s_mutex);
        if (!mine) {
            ESP_LOGW(TAG, "'%s' still running in %d context(s) - deferring unload", name, n_inside);
            return;
        }
    }
    _finish_teardown(entry);

    ESP_LOGW(TAG, "'%s' registry entry cleared after kill", name);
}

/*
 * Find the registry entry whose .text region contains 'pc'.
 * Lock-free - safe to call from exception/ISR context.
 *
 * CAUTION: the returned pointer is NOT stable against a concurrent
 * espm_registry_unload().  Callers must only use it for a name copy
 * or a purge() call - never dereference fields after releasing the CPU.
 * In practice, the exception handler runs atomically on the faulting
 * core, so a concurrent unload on the other core is the only risk.
 */
const espm_registry_entry_t *espm_registry_find_by_pc(const void *pc)
{
    uintptr_t addr = (uintptr_t)pc;
#if CONFIG_IDF_TARGET_ESP32S3
    /* Fault PCs for PSRAM modules arrive in the instruction-bus alias range
     * (0x42...).  module.text is stored as the data-bus address (0x3C...) so
     * heap_caps_free() works correctly.  Normalise to data-bus for comparison. */
    if (addr >= SOC_IROM_LOW && addr < SOC_IROM_HIGH)
        addr -= 0x06000000u;
#endif
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (s_entries[i].state == ESPM_STATE_EMPTY) continue;
        uintptr_t base = (uintptr_t)s_entries[i].module.text;
        size_t    size = s_entries[i].module.text_size;
        if (base && size && addr >= base && addr < base + size)
            return &s_entries[i];
    }
    return NULL;
}

int espm_registry_list(espm_registry_entry_t *entries, int max)
{
    if (!entries || max <= 0) {
        return 0;
    }

    int count = 0;
    xSemaphoreTake(s_mutex, portMAX_DELAY);

    for (int i = 0; i < ESPM_REGISTRY_MAX && count < max; i++) {
        if (s_entries[i].state != ESPM_STATE_EMPTY) {
            memcpy(&entries[count], &s_entries[i], sizeof(espm_registry_entry_t));
            count++;
        }
    }

    xSemaphoreGive(s_mutex);
    return count;
}

/* ---- The faulted tasks: what an exception trampoline leaves for espm_reap ----------------------------
 *
 * A task that faulted in module code cannot clean up after itself: it stands on a stack the module chose, and the cleanup takes the registry's
 * lock, deletes the module's other tasks and sleeps while the other core serves those deletes. The trampoline therefore does three things: it
 * writes its own handle and the name of its module into this table, under a spinlock of a few instructions; it wakes espm_reap; and it suspends
 * itself (espm_registry_fault_exit). espm_reap, an ordinary task of ESPM's, does the rest, with the registry's lock, the watchdog's lock and
 * the wait for the other core that every delete of a module task makes (delete_module_task_locked).
 *
 * A case is empty (handle NULL) or holds a task that is suspended, or is about to be. delete_module_task_locked(), through which every task of a
 * module is deleted, empties the case of the task it deleted once that task is off its core: the victim can no longer write the table by then,
 * so no handle outlives its task and a handle that FreeRTOS reuses is never deleted from here. A mod_stop that gets to a parked task before
 * espm_reap does leaves nothing for espm_reap to act on.
 *
 * Room for every task that can fault at once: the main task and the lent task of each module, and the children.
 *
 * Order of the locks: s_mutex, then the watchdog's lock, then this spinlock. The trampoline takes the spinlock and nothing else. */
#define ESPM_FAULTED_SLOTS  (2 * ESPM_REGISTRY_MAX + ESPM_MAX_CHILDREN)

typedef struct {
    TaskHandle_t handle;                /* NULL = free */
    char         name[ESPM_NAME_MAX];   /* the module the fault was attributed to, by the PC */
} espm_faulted_t;

static espm_faulted_t s_faulted[ESPM_FAULTED_SLOTS];
static portMUX_TYPE   s_faulted_mux = portMUX_INITIALIZER_UNLOCKED;
/* s_reaper (above): espm_reap, written by espm_registry_reaper_start() before any module runs */

/* True while a case holds `task`. */
static bool faulted_has(TaskHandle_t task)
{
    bool has = false;

    portENTER_CRITICAL(&s_faulted_mux);
    for (int i = 0; i < ESPM_FAULTED_SLOTS; i++) {
        if (s_faulted[i].handle == task) has = true;
    }
    portEXIT_CRITICAL(&s_faulted_mux);
    return has;
}

/* Empty every case that holds `task`. */
static void faulted_forget(TaskHandle_t task)
{
    portENTER_CRITICAL(&s_faulted_mux);
    for (int i = 0; i < ESPM_FAULTED_SLOTS; i++) {
        if (s_faulted[i].handle == task) {
            s_faulted[i].handle  = NULL;
            s_faulted[i].name[0] = '\0';
        }
    }
    portEXIT_CRITICAL(&s_faulted_mux);
}

/*
 * The end of a task that faulted in module code. The exception trampolines of espm_panic.c call this and nothing else; see
 * espm_registry_priv.h for the contract.
 *
 * It notes the task and the name of its module in the table above, wakes espm_reap and suspends the calling task. It takes no mutex, waits for
 * nothing, calls nothing of the firmware and creates or deletes no task, its own included: a task that deletes itself leaves a handle that the
 * idle task frees and that a killer may delete again (the double delete), and the lock it would take to clear its own record
 * is the one the killers are about to take.
 */
void espm_registry_fault_exit(const char *name)
{
    const TaskHandle_t me   = xTaskGetCurrentTaskHandle();
    int                slot = -1;

    portENTER_CRITICAL(&s_faulted_mux);
    for (int i = 0; slot < 0 && i < ESPM_FAULTED_SLOTS; i++) {
        if (s_faulted[i].handle == me) slot = i;            /* noted already: the same case */
    }
    for (int i = 0; slot < 0 && i < ESPM_FAULTED_SLOTS; i++) {
        if (s_faulted[i].handle == NULL) slot = i;
    }
    if (slot >= 0) {
        int n = 0;
        if (name != NULL) {
            for (; n < ESPM_NAME_MAX - 1 && name[n] != '\0'; n++) {
                s_faulted[slot].name[n] = name[n];          /* byte by byte: no libc inside the spinlock */
            }
        }
        s_faulted[slot].name[n] = '\0';
        s_faulted[slot].handle  = me;
    }
    portEXIT_CRITICAL(&s_faulted_mux);

    if (slot < 0) {
        ESP_EARLY_LOGE(TAG, "no room to note a faulted task: it stays parked for good");
    } else if (s_reaper != NULL) {
        xTaskNotifyGive(s_reaper);
    } else {
        ESP_EARLY_LOGE(TAG, "espm_reap does not exist: the faulted task stays parked for good");
    }
    vTaskSuspend(NULL);
    for (;;) {}   /* does not return */
}

/* ---- espm_reap: the end of a task that faulted in module code -----------------------------------------
 *
 * For each case of the table, once its task is suspended (on the other core the task may still be a few instructions from vTaskSuspend(), and a
 * delete that got there first would be followed by the suspend of a deleted task: the case is looked at again after ESPM_REAP_RETRY_MS):
 *   - the task is classified under s_mutex, by what the registry knows of it: the main task of a module, a child, the task the firmware lent
 *     (the borrower), or nothing (an esp_timer callback, TinyUSB, NimBLE, an event handler that ran module code). The module that is taken over
 *     is the one the registry knows the task under, by its handle; the name the trampoline noted is believed for a task the registry does not
 *     know and for no other (on Xtensa a task that is not pinned can read it from the case of the other core);
 *   - a child is deleted and its record and count released (kill_one_child_locked, one iteration of the kill of the children);
 *   - the module is taken over (module_killed, as the trampoline used to do): its main task, if it is still there, is deleted by that;
 *   - what is still in the table after that and is not lent is deleted here, once: a task registered with nobody, or a main task whose takeover
 *     found the module already being freed;
 *   - a lent task is only forgotten: the firmware keeps its handle and removes it through espm_registry_recycle_borrower(), and the module stays
 *     dying until then.
 * The children that did not fault keep their fate: they leave at their next checkpoint, or the stop of the module deletes them. A task that
 * faulted has no region (its record is dropped here); the module's other tasks, if a region turned the takeover away from them, are not marked: the module is
 * dying, a child leaves at its next checkpoint, and the main task ends when it leaves the call, through espm_registry_fault_exit(), which brings it back here.
 *
 * The cleanup takes a few milliseconds and, in the worst case, one wait for the other core (ESPM_REAP_WAIT_MS) per task it deletes: well under the
 * 2 s that the test on the board leaves a module to be gone. */
#define ESPM_REAP_STACK     6144    /* BYTES. A pass runs module_killed(): the firmware's USB and command hooks, the free of the module, the logs. The margin is logged */
#define ESPM_REAP_PRIO      8       /* the watchdog's: above every task a module can ask for (task_create caps them), so a module that loops cannot starve its own cleanup */
#define ESPM_REAP_RETRY_MS  10      /* a faulted task that has not finished suspending is looked at again after this */

typedef enum { REAP_NONE = 0, REAP_MAIN, REAP_CHILD, REAP_LENT } reap_class_t;
static const char *const s_reap_class_name[] = { "registered with nobody", "the main task", "a child", "a task the firmware lent" };

/* Caller holds s_mutex. How the registry knows `h`. For a child, *child_slot is its place in s_children. When `module` is not NULL, *module is the name of the
 * module the registry knows the task under - the entry it is the main task or the borrower of, the owner of its child record - or NULL for a task it does not
 * know (REAP_NONE). It points into the registry: it is valid under s_mutex and not after. */
static reap_class_t reap_classify_locked(TaskHandle_t h, int *child_slot, const char **module)
{
    if (module != NULL) *module = NULL;
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (s_entries[i].state == ESPM_STATE_EMPTY) continue;
        if (s_entries[i].task == h) {
            if (module != NULL) *module = s_entries[i].name;
            return REAP_MAIN;
        }
        if (s_entries[i].borrower == h) {
            if (module != NULL) *module = s_entries[i].name;
            return REAP_LENT;
        }
    }
    for (int i = 0; i < ESPM_MAX_CHILDREN; i++) {
        if (s_children[i].handle == h) {
            *child_slot = i;
            if (module != NULL) *module = s_children[i].owner;
            return REAP_CHILD;
        }
    }
    return REAP_NONE;
}

/* Caller holds s_mutex. Delete `task` once, and clear every record of the registry that names it. */
static void end_task_locked(TaskHandle_t task)
{
    if (!delete_module_task_locked(task)) {
        return;
    }
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (s_entries[i].state != ESPM_STATE_EMPTY && s_entries[i].task == task) s_entries[i].task = NULL;
    }
    for (int i = 0; i < ESPM_MAX_CHILDREN; i++) {
        if (s_children[i].handle != task) continue;
        espm_registry_entry_t *owner = find_entry_locked(s_children[i].owner);
        if (owner != NULL && owner->in_use > 0) owner->in_use--;
        s_children[i].handle = NULL;
        s_children[i].owner[0] = '\0';
    }
}

/* One case. True when the task has not finished suspending: the case stays, and is looked at again shortly.
 *
 * `noted` is the name the trampoline read, and it is a hint: on Xtensa the trampoline reads it from the case of the core it runs on, and a task that is not pinned
 * can have changed core since the exception (interrupts are open again after the rfe), so it can be empty, or the name of a module that did not fault; on
 * RISC-V a second fault while the trampoline logs overwrites the one buffer. The module taken over is the one the registry knows the
 * task under, by its HANDLE; `noted` is believed only for a task the registry does not know, where it is all there is. */
static bool reap_one(TaskHandle_t h, const char *noted)
{
    int          child_slot = -1;
    int          main_core  = -1;
    reap_class_t cls;
    const char  *known   = NULL;
    bool         renamed = false;
    char         name[ESPM_NAME_MAX];       /* the module this case is about */

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (!faulted_has(h)) {
        /* Another path deleted the task meanwhile (mod_stop, the recycler): delete_module_task_locked() emptied the case, and the handle is not ours to touch. */
        xSemaphoreGive(s_mutex);
        return false;
    }
    if (eTaskGetState(h) != eSuspended) {
        xSemaphoreGive(s_mutex);
        return true;
    }
    cls = reap_classify_locked(h, &child_slot, &known);
    if (known != NULL) {
        renamed = (strncmp(known, noted, ESPM_NAME_MAX) != 0);
        strlcpy(name, known, sizeof(name));
    } else {
        strlcpy(name, noted, sizeof(name));
    }
    {
        /* The main task of the same module faulted too and is not parked yet: the takeover below would delete it on its way to vTaskSuspend(NULL). Nothing has been
         * done yet, so this case is simply looked at again after ESPM_REAP_RETRY_MS. The main task has a case of its own, which does the takeover once it is parked. */
        const espm_registry_entry_t *sibling_of = find_entry_locked(name);
        if (sibling_of != NULL && sibling_of->task != NULL && sibling_of->task != h && task_is_parking_locked(sibling_of->task)) {
            xSemaphoreGive(s_mutex);
            return true;
        }
    }
    region_drop_locked(h);          /* it faulted, so it is not inside a protected call: a record left behind would only keep it from being deleted */
    const espm_registry_entry_t *mod = find_entry_locked(name);
    if (mod != NULL && mod->task != NULL && mod->task != h) {
        main_core = core_of_task(mod->task);
    }
    if (cls == REAP_LENT) {
        faulted_forget(h);          /* not ours to delete: the firmware's recycler does it, once */
    } else if (cls == REAP_CHILD) {
        espm_registry_entry_t *owner = find_entry_locked(s_children[child_slot].owner);
        if (owner != NULL) {
            (void)kill_one_child_locked(owner, child_slot);
        }
    }
    xSemaphoreGive(s_mutex);

    if (renamed) {
        ESP_LOGW(TAG, "the trampoline noted '%s' for a task that belongs to '%s': the module that owns the task is the one taken over", noted, name);
    }
    ESP_LOGW(TAG, "'%s' faulted on %s; its main task is on core %d (-1: on none)", name, s_reap_class_name[cls], main_core);
    (void)main_core; (void)s_reap_class_name; (void)renamed; (void)noted;   /* the host stubs of the hardware guard drop the arguments of a log */

    module_killed(name, NULL, -1);

    if (cls != REAP_LENT) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        if (faulted_has(h)) {
            end_task_locked(h);
        }
        xSemaphoreGive(s_mutex);
    }
    return false;
}

/* Teardowns handed over by the last child to leave (espm_registry_child_release): one flag per slot, set under s_mutex with the claim held. */
static bool s_finish_pending[ESPM_REGISTRY_MAX];

static void reaper_wake(void)
{
    if (s_reaper != NULL) xTaskNotifyGive(s_reaper);
}

static bool reaper_finish_later(espm_registry_entry_t *entry)
{
    if (s_reaper == NULL) return false;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_finish_pending[entry - s_entries] = true;
    xSemaphoreGive(s_mutex);
    xTaskNotifyGive(s_reaper);
    return true;
}

/* One look at the whole table. True when a case must be looked at again. */
static bool reap_pass(void)
{
    bool retry  = false;
    int  reaped = 0;

    /* Stops turned away by a protected call of the main task, handed over by its first leave (s_busy_stop): once the wait is over, ask for the
     * stop the normal way - notification, wait, forced delete, free. A main task that is inside a call again gets BUSY, and ends at its next leave (region_leave: deadline passed). */
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        char nm[ESPM_NAME_MAX];
        bool due = false;
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        if (s_busy_stop[i] && s_busy_posted[i] && !s_busy_asked[i] && s_entries[i].state != ESPM_STATE_EMPTY && s_slot_gen[i] == s_busy_gen[i]) {
            if ((int32_t)(xTaskGetTickCount() - s_busy_deadline[i]) >= 0) {
                strlcpy(nm, s_entries[i].name, ESPM_NAME_MAX);
                s_busy_asked[i] = true;              /* a main task back in a call ends at its next leave, the wait being over */
                due = true;
            } else {
                retry = true;
            }
        }
        xSemaphoreGive(s_mutex);
        if (due) (void)espm_registry_unload(nm);
    }

    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        bool pending = s_finish_pending[i];
        s_finish_pending[i] = false;
        xSemaphoreGive(s_mutex);
        if (pending) {
            ESP_LOGW(TAG, "'%s' last child left - completing deferred unload", s_entries[i].name);
            _finish_teardown(&s_entries[i]);
        }
    }

    if (espm_own_sweep_orphans()) retry = true;     /* what a torn-down module still held: released here, off the panic path */

    for (int i = 0; i < ESPM_FAULTED_SLOTS; i++) {
        TaskHandle_t h;
        char         name[ESPM_NAME_MAX];

        portENTER_CRITICAL(&s_faulted_mux);
        h = s_faulted[i].handle;
        memcpy(name, s_faulted[i].name, sizeof(name));
        portEXIT_CRITICAL(&s_faulted_mux);
        if (h == NULL) continue;

        if (reap_one(h, name)) retry = true; else reaped++;
    }
    if (reaped > 0) {
        ESP_LOGI(TAG, "espm_reap: %d faulted task(s) handled, stack margin %u bytes", reaped, (unsigned)uxTaskGetStackHighWaterMark(NULL));
    }
    return retry;
}

static void reaper_task(void *arg)
{
    (void)arg;
    bool retry = false;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, retry ? pdMS_TO_TICKS(ESPM_REAP_RETRY_MS) : portMAX_DELAY);
        retry = reap_pass();
    }
}

espm_err_t espm_registry_reaper_start(void)
{
    s_reaper = NULL;
    memset(s_faulted, 0, sizeof(s_faulted));
    memset(s_finish_pending, 0, sizeof(s_finish_pending));
    if (xTaskCreate(reaper_task, "espm_reap", ESPM_REAP_STACK, NULL, ESPM_REAP_PRIO, &s_reaper) != pdPASS) {
        s_reaper = NULL;
        ESP_LOGE(TAG, "failed to create espm_reap");
        return ESPM_ERR_ALLOC;
    }
    return ESPM_OK;
}

/*
 * The firmware's recycler removes the task it lent to a module (the contract is in espm_registry.h).
 *
 * The firmware deleted that handle itself, outside both of ESPM's locks, with no wait for the other core, and cleared the borrower
 * afterwards: a worker that had already ended (its handler faulted) was deleted a second time, and one that was inside a section of ESPM's
 * locks died holding them. Here the look at the borrower and the delete are ONE hold of s_mutex, through delete_module_task_locked(), and
 * the borrower is cleared in that hold, before the delete, so that nothing that looks at the entry sees the handle of a deleted task.
 *
 * Lock order for a caller that holds a lock of its own around this call (components/comm/process.c holds net_send_lock): that lock first,
 * then s_mutex, never the other way round.
 */
espm_err_t espm_registry_recycle_borrower(const char *name, TaskHandle_t task)
{
    if (!name || !name[0] || !task || task == xTaskGetCurrentTaskHandle()) {
        return ESPM_ERR_INVALID;
    }

    espm_err_t rc;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = find_entry_locked(name);
    if (entry == NULL || entry->borrower != task) {
        rc = ESPM_ERR_NOT_FOUND;        /* the module is gone, or the borrow is another task's now: this handle is still the caller's */
    } else if (region_of_task_locked(task) != NULL) {
        rc = ESPM_ERR_BUSY;             /* the task is inside a call that must not be interrupted: nothing is done, ask again */
    } else {
        entry->borrower = NULL;
        (void)delete_module_task_locked(task);
        rc = ESPM_OK;
    }
    xSemaphoreGive(s_mutex);
    return rc;
}

/*
 * The host removes a task of its own (the contract is in espm_registry.h). It is the delete of every task of a module: the look at
 * what the registry follows and the delete are ONE hold of s_mutex, the watchdog's mutex is taken around the delete, and the wait for the other core
 * runs with both held (delete_module_task_locked). A task the registry follows is refused: ESPM ends those with their module. It is a call apart from
 * espm_registry_recycle_borrower() because the two answer opposite questions about the same handle: that one deletes iff the task IS the module's
 * borrower, this one iff it is NOT followed at all, and a NULL module name, which that one refuses, cannot be allowed to mean "any task".
 */
espm_err_t espm_registry_delete_host_task(TaskHandle_t task)
{
    if (!task || task == xTaskGetCurrentTaskHandle()) {
        return ESPM_ERR_INVALID;
    }

    int        child_slot = -1;
    espm_err_t rc         = ESPM_OK;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (task == s_reaper || reap_classify_locked(task, &child_slot, NULL) != REAP_NONE) {
        rc = ESPM_ERR_INVALID;          /* a task of ESPM's, or one the registry follows: ESPM ends it, with its module */
    } else if (!delete_module_task_locked(task)) {
        rc = ESPM_ERR_BUSY;             /* a protected call is recorded for it: nothing was done, ask again */
    }
    xSemaphoreGive(s_mutex);
    return rc;
}

/* ── Regions: the two calls the wrappers of the long syscalls make (see the table of regions above) ─────── */

/* Open a region for the calling task around a call that holds a lock nobody can give back. False when the caller belongs to no module, the
 * module is being taken down (it is dying), or the table is full: the wrapper then refuses the syscall (-1) and the foreign call is not made. */
bool espm_registry_region_enter(void)
{
    const TaskHandle_t me = xTaskGetCurrentTaskHandle();
    bool ok = false;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_registry_entry_t *entry = owner_of_current_locked();
    if (entry != NULL && !entry->dying) {
        espm_region_t *slot = region_slot_locked(me);           /* a record left by a task that ended inside a call, whose handle was reused */
        for (int i = 0; slot == NULL && i < ESPM_REGION_SLOTS; i++) {
            if (s_region[i].task == NULL) slot = &s_region[i];
        }
        if (slot != NULL) {
            slot->task         = me;
            slot->owner        = (int)(entry - s_entries);
            slot->since        = xTaskGetTickCount();
            slot->lapsed       = false;
            /* The module's watchdog counts from the last watchdog_feed(), which only the main task makes and cannot while it is inside the
             * call: its deadline is pushed to the bound of the region (order of the locks: s_mutex, then the watchdog's). */
            if (entry->task == me && entry->wd_handle >= 0) {
                espm_watchdog_extend(entry->wd_handle, ESPM_REGION_MAX_MS);
            }
            ok = true;
        }
    }
    xSemaphoreGive(s_mutex);
    return ok;
}

/* Close the region of the calling task, at every return of the foreign call. The main task of a module that was taken down while the task was inside the call
 * does not go back into module code: it ends here, through the path of a fault, whether the bound of the region has passed or not. Nothing was noted on the
 * task for that: what is asked is the state of the module, which the takeover left dying. A child of a module that is dying leaves here too, as at any
 * checkpoint. */
void espm_registry_region_leave(void)
{
    const TaskHandle_t me = xTaskGetCurrentTaskHandle();
    char name[ESPM_NAME_MAX] = {0};
    bool end = false, notify_self = false, wake_reaper = false;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    espm_region_t *region = region_slot_locked(me);         /* the record stays after the bound: lapsed, but it is the task's until the task leaves */
    if (region != NULL) {
        espm_registry_entry_t *entry = &s_entries[region->owner];
        if (entry->state != ESPM_STATE_EMPTY && entry->task == me) {
            const int idx = (int)(entry - s_entries);
            end = entry->dying;
            if (!end && s_busy_stop[idx]) {
                if (!s_busy_posted[idx]) {
                    /* First call left since the stop was turned away: the task goes back into module code, which sees should_exit() true and
                     * runs its STOP as after any stop; espm_reap asks for the stop again when the wait is over. */
                    s_busy_posted[idx] = true;
                    s_busy_deadline[idx] = xTaskGetTickCount() + pdMS_TO_TICKS(ESPM_STOP_WAIT_MS);
                    notify_self = true;
                    wake_reaper = true;
                } else if ((int32_t)(xTaskGetTickCount() - s_busy_deadline[idx]) >= 0) {
                    end = true;      /* the wait is over and the task is back in a call: it never polled; it ends here, outside every lock */
                }
            }
            if (end) {
                strlcpy(name, entry->name, ESPM_NAME_MAX);
            }
            if (entry->wd_handle >= 0) {
                (void)espm_watchdog_feed(entry->wd_handle);     /* the call was the module's silence: count again from here */
            }
        }
        region->task = NULL;
    }
    xSemaphoreGive(s_mutex);

    if (notify_self) xTaskNotifyGive(me);
    if (wake_reaper) reaper_wake();
    if (end) {
        espm_registry_fault_exit(name);                      /* never returns */
    }
    if (espm_child_should_stop()) {
        espm_child_stop_now();                               /* never returns */
    }
}

/* True while `task` is inside a region that has not lapsed. */
bool espm_registry_in_region(TaskHandle_t task)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    const bool in = (region_of_task_locked(task) != NULL);
    xSemaphoreGive(s_mutex);
    return in;
}
