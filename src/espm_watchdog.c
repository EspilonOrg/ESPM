/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Per-Module Watchdog
 */
#include "espm_watchdog.h"
#include "espm_watchdog_priv.h"
#include "espm_types.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"

static const char *TAG = "espm_wd";

/* When the watchdog kills a hung module, watchdog_task runs the whole
 * teardown (watchdog_task -> espm_registry_on_module_killed: cmd_unregister
 * loop, espm_unload, free, logs) on THIS task's stack: 2048 bytes is not enough.
 *
 * Open point: the heavy teardown could be delegated out of the watchdog task
 * (worker task / event queue) so that a deeper teardown (USB, BLE, bus
 * resources) cannot overflow it. 6144 is a bump, not a bound. */
#define ESPM_WD_STACK_SIZE 6144

/* Time a hung module's task gets to react to its notification before the watchdog kills it. */
#define ESPM_WD_KILL_GRACE_MS 200

typedef struct {
    TaskHandle_t task;
    char         name[16];
    uint32_t     timeout_ticks;
    uint32_t     last_feed;
    bool         active;
    /* The watchdog gave up on this slot's module (expiry) but the registry has not
     * been told yet. The slot is not handed to anyone until it has been: before,
     * it went straight back to the pool, and a mod_stop of the expired module that
     * still held the index released the slot of whoever had been given it. */
    bool         retired;
    /* The module's main task is inside a call it must not be killed in (a region of the registry) and cannot feed the watchdog: the
     * checker skips the slot until extended_until, the end of the longest region. Cleared by a feed (the exit of the region) and by unregister. */
    bool         extended;
    uint32_t     extended_until;
} wd_entry_t;

static wd_entry_t              s_entries[ESPM_REGISTRY_MAX];
static SemaphoreHandle_t       s_mutex;
static espm_watchdog_kill_cb_t s_kill_cb;
static bool                    s_started = false;

/* ── checker task ─────────────────────────────────────────── */

static void watchdog_task(void *arg)
{
    (void)arg;
#ifdef CONFIG_ESPM_WATCHDOG_CHECK_MS
    const TickType_t period = pdMS_TO_TICKS(CONFIG_ESPM_WATCHDOG_CHECK_MS);
#else
    const TickType_t period = pdMS_TO_TICKS(500);
#endif

    for (;;) {
        vTaskDelay(period);

        /* Serve expired entries ONE AT A TIME, reading the table again under the
         * mutex for each. This used to collect every expired handle in one pass
         * and use them one after the other, outside the mutex: the second
         * module's notify came 200 ms (plus the first teardown) after its handle
         * was taken, and a mod_stop of that module in between had already freed
         * its TCB, so the notify landed on a freed task or on an unrelated one
         * that had been given the same TCB, and the kill callback was then called
         * for a module that no longer existed.
         *
         * Now an entry stays registered, and so stays unregistrable, until the
         * moment it is served, and the notify is sent under the mutex: any
         * unregister (which mod_stop does BEFORE it lets the task die) either
         * ran first, and the entry is gone from this scan, or waits for us, and
         * the task is still there. The waits between two entries are the same
         * as before; only the 500 ms period is not restarted for each of them. */
        for (;;) {
            if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
                break;
            }

            uint32_t now  = xTaskGetTickCount();
            int      slot = -1;
            for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
                wd_entry_t *e = &s_entries[i];
                if (e->active && (uint32_t)(now - e->last_feed) > e->timeout_ticks &&
                    !(e->extended && (int32_t)(e->extended_until - now) > 0)) {
                    slot = i;
                    break;
                }
            }
            if (slot < 0) {
                xSemaphoreGive(s_mutex);
                break;
            }

            wd_entry_t  *e = &s_entries[slot];
            char         name[16];
            TaskHandle_t task = e->task;
            memcpy(name, e->name, sizeof(name));
            ESP_LOGW(TAG, "module '%s' watchdog expired (%lu > %lu ticks)",
                     name,
                     (unsigned long)(now - e->last_feed),
                     (unsigned long)e->timeout_ticks);

            e->active  = false;
            e->task    = NULL;
            e->retired = true;      /* not reusable until the registry knows */

            /* Soft kill first: notify the task to stop itself cleanly.
             * This lets it release mutexes, free resources, and avoid
             * the Store access fault caused by vTaskDelete on a task
             * that holds a FreeRTOS mutex. Sent while the mutex is
             * held, see above. */
            if (task) {
                xTaskNotifyGive(task);
            }

            /* Release mutex before waiting and before kill_cb to avoid
             * blocking watchdog_feed() in surviving modules during cleanup.
             *
             * The slot is retired from the mark above until the callback has returned, and espm_watchdog_expired() answers true for it: the
             * registry shows that to should_exit(). A task that polls should_exit() sees the expiry during the grace window below, leaves
             * by itself and runs its STOP; before, only the callback made should_exit() true, after the window, and the task was deleted
             * at the end of a wait that could not have served it. */
            xSemaphoreGive(s_mutex);

            if (task) {
                vTaskDelay(pdMS_TO_TICKS(ESPM_WD_KILL_GRACE_MS));

                /* eTaskGetState() on a TCB freed by the idle task (possible
                 * within the grace window on low-activity links like GPRS) causes
                 * a StoreProhibited fault (NULL write inside vTaskDelete).
                 * The module task clears entry->task and calls vTaskDelete(NULL)
                 * before we reach here, so no force-delete is needed. */
            }
            /* The slot goes with the call: it is the identity of this registration
             * (it stays retired, so nobody else can hold the index, until the
             * callback has returned), and the one thing the name and the handle
             * cannot say once a mod_stop and a mod_load of the same name have
             * happened in the window above. */
            if (s_kill_cb)
                s_kill_cb(name, task, slot);

            /* The registry has been told (its entry no longer holds this index):
             * the slot may be handed out again. */
            if (xSemaphoreTake(s_mutex, portMAX_DELAY) == pdTRUE) {
                s_entries[slot].retired = false;
                xSemaphoreGive(s_mutex);
            }
        }
    }
}

/* ── public API ───────────────────────────────────────────── */

espm_err_t espm_watchdog_start(UBaseType_t priority, BaseType_t core)
{
    if (s_started) {
        return ESPM_OK;
    }

    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) {
        ESP_LOGE(TAG, "failed to create mutex");
        return ESPM_ERR_ALLOC;
    }

    memset(s_entries, 0, sizeof(s_entries));

    BaseType_t ret;
    if (core == ESPM_CORE_ANY) {
        ret = xTaskCreate(watchdog_task, "espm_wd", ESPM_WD_STACK_SIZE,
                          NULL, priority, NULL);
    } else {
        ret = xTaskCreatePinnedToCore(watchdog_task, "espm_wd",
                                      ESPM_WD_STACK_SIZE,
                                      NULL, priority, NULL, core);
    }

    if (ret != pdPASS) {
        ESP_LOGE(TAG, "failed to create watchdog task");
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
        return ESPM_ERR_ALLOC;
    }

    s_started = true;
    ESP_LOGI(TAG, "watchdog started");
    return ESPM_OK;
}

int espm_watchdog_register(TaskHandle_t task, const char *name,
                           uint32_t timeout_ms)
{
    if (!s_started || !task || !name) {
        return ESPM_ERR_INVALID;
    }
    if (timeout_ms < 100) {
        ESP_LOGE(TAG, "timeout_ms=%lu too small (min 100)", (unsigned long)timeout_ms);
        return ESPM_ERR_INVALID;
    }

    if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
        return ESPM_ERR_INVALID;
    }

    /* Dedup: return existing slot if this task is already registered */
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (s_entries[i].active && s_entries[i].task == task) {
            s_entries[i].timeout_ticks = pdMS_TO_TICKS(timeout_ms);
            s_entries[i].last_feed     = xTaskGetTickCount();
            xSemaphoreGive(s_mutex);
            return i;
        }
    }

    int slot = -1;
    for (int i = 0; i < ESPM_REGISTRY_MAX; i++) {
        if (!s_entries[i].active && !s_entries[i].retired) {
            slot = i;
            break;
        }
    }

    if (slot < 0) {
        xSemaphoreGive(s_mutex);
        ESP_LOGE(TAG, "no free watchdog slots");
        return ESPM_ERR_REGISTRY;
    }

    wd_entry_t *e = &s_entries[slot];
    e->task          = task;
    strncpy(e->name, name, sizeof(e->name) - 1);
    e->name[sizeof(e->name) - 1] = '\0';
    e->timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    e->last_feed     = xTaskGetTickCount();
    e->active        = true;
    e->extended      = false;

    xSemaphoreGive(s_mutex);
    ESP_LOGI(TAG, "registered '%s' slot=%d timeout=%lums",
             e->name, slot, (unsigned long)timeout_ms);
    return slot;
}

espm_err_t espm_watchdog_feed(int handle)
{
    if (handle < 0 || handle >= ESPM_REGISTRY_MAX || !s_started) {
        return ESPM_ERR_INVALID;
    }

    if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
        return ESPM_ERR_INVALID;
    }

    if (!s_entries[handle].active) {
        xSemaphoreGive(s_mutex);
        return ESPM_ERR_INVALID;
    }

    s_entries[handle].last_feed = xTaskGetTickCount();
    s_entries[handle].extended  = false;        /* a feed ends the extension of a region */
    xSemaphoreGive(s_mutex);
    return ESPM_OK;
}

espm_err_t espm_watchdog_unregister(int handle)
{
    if (handle < 0 || handle >= ESPM_REGISTRY_MAX || !s_started) {
        return ESPM_ERR_INVALID;
    }

    if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
        return ESPM_ERR_INVALID;
    }

    s_entries[handle].active = false;
    s_entries[handle].extended = false;
    s_entries[handle].task   = NULL;  /* clear handle - prevents stale vTaskDelete on SMP */
    ESP_LOGI(TAG, "unregistered slot=%d", handle);

    xSemaphoreGive(s_mutex);
    return ESPM_OK;
}

void espm_watchdog_set_kill_cb(espm_watchdog_kill_cb_t cb)
{
    s_kill_cb = cb;
}

/* ── lock for the registry's deletes (see espm_watchdog_priv.h) ─────────────────────────────── */

void espm_watchdog_hold(void)
{
    if (s_mutex) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
    }
}

void espm_watchdog_release(void)
{
    if (s_mutex) {
        xSemaphoreGive(s_mutex);
    }
}

void espm_watchdog_extend(int handle, uint32_t ms)
{
    if (handle < 0 || handle >= ESPM_REGISTRY_MAX || !s_started) {
        return;
    }
    if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }
    wd_entry_t *e = &s_entries[handle];
    if (e->active) {                    /* a slot that expired or was unregistered is not brought back */
        e->extended       = true;
        e->extended_until = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
    }
    xSemaphoreGive(s_mutex);
}

bool espm_watchdog_expired(int handle)
{
    if (handle < 0 || handle >= ESPM_REGISTRY_MAX || !s_started) {
        return false;
    }
    return s_entries[handle].retired;       /* set by the checker under its mutex before it notifies the task; read without it, see the header */
}
