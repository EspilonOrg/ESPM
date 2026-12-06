/* SPDX-License-Identifier: MIT */
/*
 * sim.h - control surface of the one-thread FreeRTOS model (sim.c).
 *
 * The model is deliberately small. It runs ONE logical task at a time, in the
 * caller's own thread, and a "task" is a function that is run to completion (or
 * until it parks) when the test says so:
 *
 *  - xTaskCreate()/xTaskCreatePinnedToCore() allocate a handle and, depending on
 *    sim_preempt_children / sim_run_main_tasks, run the new task before returning
 *    (a task of higher priority than its creator preempts it at creation).
 *  - If the creator holds a mutex at that moment, the new task is run when the
 *    mutex is given instead: it would block on its first take of that mutex, and
 *    runs the moment it is released. A module task's first action that matters
 *    here (child_exit, a bus claim, should_exit) is exactly such a take.
 *  - vTaskDelete(NULL) and a ulTaskNotifyTake(portMAX_DELAY) with nothing pending
 *    never return: they unwind to the run (delete) or park the task (wait).
 *  - Time only moves when a task calls vTaskDelay or the test adds to sim_now.
 *
 * Misuse is COUNTED, never silently absorbed: a notification or a delete aimed at
 * a task that no longer exists (sim_stale_*), a core id the chip does not have
 * (sim_assert_fail: the IDF's configASSERT, which reboots the board), and a lock
 * the model cannot schedule (sim_would_block, sim_deadlock, sim_bad_give: the
 * runner fails the case, because its verdict would not be trustworthy).
 *
 * Two facilities were added for the lifecycle cases, both opt-in, so the older groups
 * run exactly as before:
 *
 *  - Coroutines (sim_coroutines). A task created while the flag is up runs on a stack of its own
 *    and can be RESUMED: a wait for a notification that has not come yields to whoever resumed
 *    the task, and the task goes on from there when the notification is pending and the test, or a
 *    vTaskDelay of the running context, gives it a turn. A module whose EXEC loops on
 *    should_exit() calls sim_yield() where the board would sleep. Without the flag a task that
 *    parks is abandoned, as before, and it cannot run its STOP.
 *  - A task that is deleted while it "loops on" a lock. The model cannot freeze a task in the
 *    middle of a call, so the test says which locks the task takes in a tight loop
 *    (loops_on[]). A task deleted by ANOTHER task while such a lock is free dies holding it, as
 *    the kernel lets it: the lock stays taken for ever and sim_died_holding counts it. A lock
 *    that the deleting task itself holds cannot be held by the victim (mutual exclusion), so the
 *    victim is outside its section and nothing leaks. That is the whole difference between a
 *    kill made with the registry and watchdog locks and a kill made without them.
 *
 *  - The other core (other_core and sim_ipi_ticks). vTaskDelete() of a task that runs on the OTHER core does not end it before the call
 *    returns: the kernel lists it as deleted, sends that core a yield request and returns (ESP-IDF v5.3.2 tasks.c:1413), and the victim runs on until
 *    the request is served. The model keeps such a victim "on its core" for sim_ipi_ticks ticks of the deleting task's vTaskDelay(), and the core
 *    answers xTaskGetCurrentTaskHandleForCore(1) with it meanwhile. A lock the victim loops on (loops_on) and that is given back inside that window
 *    is taken by it, and it dies holding it: that is what a lock given right after the delete costs on the classic.
 *
 *  - The trampoline. A task flagged in_trampoline is "inside an exception trampoline": every mutex it takes is counted
 *    (sim_takes_in_trampoline), which is how a case says that a trampoline must take none. eTaskGetState() answers for a live task; asked
 *    about a deleted one it counts a stale use (sim_stale_delete) and answers "suspended", so that a stale handle is acted on and the
 *    counters show what it did, instead of hanging the model.
 *
 * What neither can say: how long a section really takes on a core, or what a second core does
 * between two instructions. They prove the ORDER of operations, not the odds.
 */
#ifndef SIM_H
#define SIM_H

#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <ucontext.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

struct sim_mutex;

typedef struct sim_task {
    char              name[16];
    bool              alive;        /* false once deleted: its TCB is gone */
    bool              parked;       /* waiting forever for a notification */
    bool              ran;
    TaskFunction_t    fn;
    void             *arg;
    UBaseType_t       prio;
    BaseType_t        core;
    uint32_t          notif;
    void             *tls[4];
    struct sim_mutex *held;         /* the mutex this task holds, if any */
    jmp_buf          *exit_jb;      /* set while the task runs inline */
    struct sim_mutex *loops_on[2];  /* locks this task takes in a tight loop: a kill lands inside their section (see above) */
    bool              coro;         /* runs on a stack of its own (sim_coroutines) */
    bool              started;
    ucontext_t        ctx, back;
    void             *stack;
    bool              other_core;   /* runs on the core the deleting task is not on (see sim_ipi_ticks) */
    int               window;       /* ticks left before the other core serves the yield request of its delete; >0: still running */
    bool              suspended;    /* vTaskSuspend: alive, and never scheduled again */
    bool              in_trampoline; /* the task is inside an exception trampoline: every mutex it takes is counted (sim_takes_in_trampoline) */
} sim_task_t;

extern sim_task_t *sim_cur;                     /* the task that is running */
extern uint32_t    sim_now;                     /* ticks (1 tick = 1 ms) */
extern int         sim_cores;                   /* portNUM_PROCESSORS */
extern bool        sim_preempt_children;        /* xTaskCreate: the new task runs first */
extern bool        sim_run_main_tasks;          /* xTaskCreatePinnedToCore: ditto */
extern void      (*sim_delay_hook)(TickType_t); /* called by every vTaskDelay */
extern int         sim_delay_limit;             /* >0: the (limit+1)th vTaskDelay escapes */
extern int         sim_delay_count;
extern jmp_buf     sim_escape;

extern int sim_stale_notify;    /* xTaskNotifyGive on a deleted task */
extern int sim_stale_delete;    /* vTaskDelete on an already deleted task */
extern int sim_assert_fail;     /* xTaskCreatePinnedToCore with a core the chip lacks */
extern int sim_would_block;
extern int sim_deadlock;
extern int sim_bad_give;
extern int sim_creates;
extern int sim_forced_deletes;  /* vTaskDelete of a live task by ANOTHER task */
extern int sim_died_holding;    /* locks left taken for ever by a task deleted inside their section */
extern bool sim_coroutines;     /* tasks created from now on run on their own stack and can be resumed */
extern int  sim_suspended;      /* vTaskSuspend calls on a live task: a self-suspend never returns and the task is never scheduled again */
extern int  sim_ipi_ticks;      /* >0: a task flagged other_core that is deleted keeps running this many ticks (see above); 0 = ends at once */
extern int  sim_takes_in_trampoline;    /* xSemaphoreTake calls made by a task flagged in_trampoline: a trampoline takes no lock */

void   *sim_mutex_nth(int i);   /* the i-th mutex created since sim_reset (0: the registry's, 1: the watchdog's) */
void    sim_yield(void);        /* a coroutine task gives the CPU back until the next turn it is given */

/* The model of NVS (stubs/nvs.h declares the calls, sim.c keeps the store; sim_reset empties it). */
extern int  sim_nvs_opens;                      /* nvs_open calls, the refused ones included */
extern char sim_nvs_last_ns[32];                /* the namespace the latest nvs_open was given ("" before any) */
extern void (*sim_nvs_hook)(void);              /* run at the start of every nvs_open: "another context acts while a task is inside an NVS call" */
int         sim_nvs_value(const char *ns, const char *key, void *buf, size_t cap);
                                                /* bytes stored under (ns, key), -1 if nothing; copies up to cap */

void        sim_reset(void);                    /* fresh world, "dispatcher" is current */
sim_task_t *sim_new_task(const char *name);     /* a task that already exists */
sim_task_t *sim_find(const char *name);         /* latest task with that name */
void        sim_run(sim_task_t *t);             /* give a created task the CPU now */

#endif
