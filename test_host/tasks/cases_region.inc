/* SPDX-License-Identifier: MIT */
/*
 * Group "region": a task inside a call it must not be killed in.
 *
 * nvs_set, nvs_get and nvs_del (and modem_at, modem_signal, modem_sms_send, whose wrappers test_host/test_radio_region.c runs) hold a lock that
 * nobody can give back if the task is deleted inside them; the NVS lock is the whole firmware's. Their wrappers open a REGION of the registry
 * around the foreign call. These cases run the REAL NVS wrappers of the tree (run.sh cuts them out of src/espm_syscall.c) in the main task of a
 * module, or in the worker the firmware lent to it, and make another context act at the one moment that matters, INSIDE the call: the hook of
 * the model's nvs_open (sim_nvs_hook, sim.h). What they prove is the order of operations, never the odds that a real core falls into the window.
 *
 *   - mod_stop inside the call answers ESPM_ERR_BUSY and deletes nothing; asked again after the exit, it stops the module;
 *   - a kill due inside the call (the watchdog's, the panic path's) is not carried out there, the free of the module waits, and the task ends
 *     itself when it leaves, without going back into module code;
 *   - the watchdog does not expire the module inside the call, and counts again from the exit;
 *   - the host's recycler answers ESPM_ERR_BUSY for the worker inside the call, and removes it once it is out;
 *   - a region lapses after its bound, and the kill goes through then;
 *   - the region is open during the foreign call of each syscall and closed at every return, the failures included.
 *
 * Each case is red on the tree before the regions: there the killers act inside the call, and the messages say so.
 */

#if __has_include("espm_registry_priv.h")
#include "espm_registry_priv.h"
#endif

#ifndef ESPM_REGION_MAX_MS
#define ESPM_REGION_MAX_MS 300000       /* written out so that this file also builds against a tree from before the regions, to fail there */
#endif
#define RG_ERR_BUSY (-13)

/* Weak: a tree from before the regions has no such function, and the cases must still build against it. */
extern bool espm_registry_in_region(TaskHandle_t task) __attribute__((weak));

static int  rg_rc = -99;                /* what the NVS call of the task answered */
static bool rg_returned;                /* the task went back into the code of its module after the call */
static void (*rg_inside)(void);         /* what another context does while the task is inside the NVS call */
static int  rg_calls, rg_calls_in_region;

/* Installed as the hook of the model's nvs_open: runs at the start of each NVS call, with the task inside it. */
static void rg_hook(void)
{
    sim_task_t *me = sim_cur;
    rg_calls++;
    if (espm_registry_in_region && espm_registry_in_region(me)) rg_calls_in_region++;
    if (rg_inside) rg_inside();
    sim_cur = me;
}

static void rg_arm(void (*what_happens_inside)(void))
{
    rg_inside = what_happens_inside;
    rg_calls = rg_calls_in_region = 0;
    rg_returned = false;
    rg_rc = -99;
    sim_nvs_hook = rg_hook;
}

static void rg_disarm(void)
{
    sim_nvs_hook = NULL;
    rg_inside = NULL;
}

/* The main task of a module: an NVS write in EXEC, then the wait for the stop notification every module's task ends with. */
static void rg_main_task(void *arg)
{
    (void)arg;
    rg_rc = wrap_nvs_set("k", "v", 1);
    rg_returned = true;
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

/* ── mod_stop inside the call is refused, and works once the task is out ──────────────────────────── */

static espm_err_t rg_stop_rc;

static void rg_stop_inside(void)
{
    sim_cur = sim_find("dispatcher");
    rg_stop_rc = espm_registry_unload("A");
}

CASE(lifecycle_region_stop_is_refused_busy_inside_and_works_after_the_exit) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    a->fn = rg_main_task;
    rg_stop_rc = ESPM_OK;
    rg_arm(rg_stop_inside);
    sim_run(a);
    rg_disarm();

    espm_registry_entry_t e;
    EXPECT(rg_calls_in_region == 1, "precondition: the task was not inside a region during its NVS call (%d of %d calls)", rg_calls_in_region, rg_calls);
    EXPECT((int)rg_stop_rc == RG_ERR_BUSY,
           "mod_stop answered %d to a module whose task was inside an NVS call, expected ESPM_ERR_BUSY (%d)", (int)rg_stop_rc, RG_ERR_BUSY);
    EXPECT(sim_forced_deletes == 0, "mod_stop deleted %d task(s) inside an NVS call: the NVS lock, the whole firmware's, would stay taken for ever",
           sim_forced_deletes);
    EXPECT(entry_info("A", &e) && e.stop_requested, "the refused stop left no trace: the module cannot see it once it is out of the call");

    /* The request is kept: the task is handed back to its module with the stop visible (a module that polls runs its STOP), and espm_reap asks for the
     * stop again once the wait is over: the module is then freed once. */
    EXPECT(rg_returned, "the task did not come back into module code after the call: its STOP could not run");
    sim_now += 600;   /* ESPM_STOP_WAIT_MS (500) + margin */
    run_reaper();
    EXPECT(!entry_info("A", &e), "the pending stop did not take effect once the wait was over (alive=%d)", (int)a->alive);
    EXPECT(g_unload_calls == 1, "the module was freed %d time(s), expected once", g_unload_calls);
    espm_err_t rc2 = espm_registry_unload("A");
    EXPECT(rc2 == ESPM_ERR_NOT_FOUND, "mod_stop asked again after the module left answered %d, expected NOT_FOUND", (int)rc2);
    END;
}

/* ── a kill due inside the call waits for the exit, and the module is not freed under the task ────── */

static int rg_freed_inside;

static void rg_take_down_inside(void)
{
    sim_cur = sim_find("dispatcher");
    espm_registry_on_module_killed("A", NULL);          /* the kill path: a watchdog expiry, a fault of another task */
    espm_registry_leave("A");                           /* the command the dispatcher had accepted ends: it is the last one out */
    rg_freed_inside = g_unload_calls;
}

CASE(lifecycle_region_kill_waits_for_the_exit_and_the_module_is_not_freed_under_the_task) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    EXPECT(espm_registry_enter("A"), "precondition: the dispatcher could not borrow the module (a command was accepted)");
    a->fn = rg_main_task;
    rg_freed_inside = -1;
    rg_arm(rg_take_down_inside);
    sim_run(a);
    rg_disarm();

    espm_registry_entry_t e;
    EXPECT(rg_calls_in_region == 1, "precondition: the task was not inside a region during its NVS call (%d of %d calls)", rg_calls_in_region, rg_calls);
    EXPECT(rg_freed_inside == 0,
           "the module was freed %d time(s) while its main task was still inside an NVS call: the task would come back into freed text", rg_freed_inside);
    EXPECT(sim_forced_deletes == 0,
           "the kill path deleted %d task(s) from outside: the task of A was inside an NVS call and must end itself when it leaves", sim_forced_deletes);
    run_reaper();                                       /* the task left the region through the path of a fault: it is parked, and espm_reap ends it */
    EXPECT(!a->alive, "the task did not end when it left the call: its module had been taken down");
    EXPECT(!rg_returned, "the task went back into the code of its module after the call, though the module was taken down meanwhile");
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    EXPECT(!entry_info("A", &e) && g_unload_calls == 1, "the module was not freed exactly once after the exit (%d free(s))", g_unload_calls);
    END;
}

/* ── the watchdog does not expire a module inside the call, and counts again from the exit ───────── */

static void rg_watchdog_sweeps(void)
{
    sim_now += 5000;                                    /* five seconds inside the call: the watchdog of the module (1000 ms) is long overdue */
    wd_cycle(1);
}

CASE(lifecycle_region_watchdog_skips_the_slot_inside_and_counts_again_after_the_exit) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    a->fn = rg_main_task;
    rg_arm(rg_watchdog_sweeps);
    sim_run(a);
    rg_disarm();

    EXPECT(rg_calls_in_region == 1, "precondition: the task was not inside a region during its NVS call (%d of %d calls)", rg_calls_in_region, rg_calls);
    EXPECT(sim_forced_deletes == 0 && a->alive,
           "the watchdog killed the task of A (%d delete(s)) after 5 s inside an NVS call, which cannot feed it: the lock of NVS would stay taken",
           sim_forced_deletes);
    EXPECT(rg_returned && rg_rc == 0, "the NVS call of the task did not complete and return (rc=%d)", rg_rc);

    /* The exit fed the watchdog: shortly after, the module (1000 ms) is not due. The checker looks 500 ms into its first sleep. */
    sim_now += 100;
    wd_cycle(0);
    EXPECT(sim_forced_deletes == 0 && a->alive,
           "the watchdog expired the module 600 ms after the call returned: the exit did not feed it, the 5 s of the call counted against it");

    /* ... and it counts again: a long silence is an expiry. */
    sim_now += 1200;
    wd_cycle(1);
    EXPECT(sim_forced_deletes == 1 && !a->alive,
           "the watchdog no longer expires the module after the call: the extension was not lifted (%d delete(s))", sim_forced_deletes);
    END;
}

/* ── the host's recycler is told BUSY for the worker inside the call ───────────────────────────────── */

static sim_task_t *rg_worker;
static espm_err_t  rg_recycle_rc;

static void rg_recycle_inside(void)
{
    sim_cur = sim_find("dispatcher");
    rg_recycle_rc = espm_registry_recycle_borrower("A", rg_worker);
}

/* The worker the firmware lent to the module: it takes the borrow, runs a handler that writes to NVS, then waits for the next command. */
static void rg_worker_task(void *arg)
{
    (void)arg;
    espm_registry_set_borrower("A");
    rg_rc = wrap_nvs_set("k", "v", 1);
    rg_returned = true;
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

CASE(lifecycle_region_recycler_answers_busy_inside_and_removes_the_worker_after) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    EXPECT(espm_registry_enter("A"), "precondition: the dispatcher could not borrow the module (a command was accepted)");
    rg_worker = sim_new_task("espm_cmdw");
    rg_worker->fn = rg_worker_task;
    rg_recycle_rc = ESPM_OK;
    rg_arm(rg_recycle_inside);
    sim_run(rg_worker);
    rg_disarm();

    EXPECT(rg_calls_in_region == 1, "precondition: the worker was not inside a region during its NVS call (%d of %d calls)", rg_calls_in_region, rg_calls);
    EXPECT((int)rg_recycle_rc == RG_ERR_BUSY,
           "the recycler answered %d for the worker inside an NVS call, expected ESPM_ERR_BUSY (%d)", (int)rg_recycle_rc, RG_ERR_BUSY);
    EXPECT(sim_forced_deletes == 0 && rg_worker->alive,
           "the recycler deleted the worker (%d delete(s)) inside an NVS call: the lock of NVS would stay taken for the whole firmware", sim_forced_deletes);

    espm_err_t rc2 = espm_registry_recycle_borrower("A", rg_worker);
    EXPECT(rc2 == ESPM_OK, "the recycler answered %d once the worker was out of the call, expected ESPM_OK", (int)rc2);
    EXPECT(!rg_worker->alive && sim_forced_deletes == 1, "the worker was deleted %d time(s) once it was out, expected once", sim_forced_deletes);
    espm_registry_leave("A");
    END;
}

/* ── a region lapses after its bound: the kill goes through ────────────────────────────────────────── */

static espm_err_t rg_stop_rc2;

static void rg_stop_around_the_bound(void)
{
    sim_cur = sim_find("dispatcher");
    sim_now += ESPM_REGION_MAX_MS - 1000;
    rg_stop_rc = espm_registry_unload("A");             /* one second inside the bound */
    sim_now += 2000;
    rg_stop_rc2 = espm_registry_unload("A");            /* one second past it */
}

CASE(lifecycle_region_lapses_after_its_bound_and_the_kill_goes_through) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    a->fn = rg_main_task;
    rg_stop_rc = rg_stop_rc2 = ESPM_ERR_NOT_FOUND;
    rg_arm(rg_stop_around_the_bound);
    sim_run(a);
    rg_disarm();

    espm_registry_entry_t e;
    EXPECT((int)rg_stop_rc == RG_ERR_BUSY,
           "mod_stop answered %d one second inside the bound of the region, expected ESPM_ERR_BUSY (%d)", (int)rg_stop_rc, RG_ERR_BUSY);
    EXPECT(rg_stop_rc2 == ESPM_OK,
           "mod_stop answered %d one second past the bound of the region, expected ESPM_OK: a task stuck that long must not keep its module for ever",
           (int)rg_stop_rc2);
    EXPECT(sim_forced_deletes == 1, "the stop past the bound deleted %d task(s), expected the one of A", sim_forced_deletes);
    EXPECT(!entry_info("A", &e), "A is still registered after a stop past the bound of its region");
    END;
}

/* ── the region is open during every NVS call and closed at every return ───────────────────────────── */

static bool rg_in_region_after;

static void rg_all_calls_task(void *arg)
{
    (void)arg;
    char buf[8];
    size_t n = sizeof(buf);
    int refused = 0;
    refused += wrap_nvs_get("x", buf, &n) != 0;                         /* the namespace does not exist yet: nvs_open itself fails */
    refused += wrap_nvs_set("k", "v", 1) != 0;                          /* ok */
    n = sizeof(buf);
    refused += wrap_nvs_get("k", buf, &n) != 0;                         /* ok */
    n = sizeof(buf);
    refused += wrap_nvs_get("nokey", buf, &n) != 0;                     /* key not found */
    refused += wrap_nvs_set("a-key-longer-than-fifteen", "v", 1) != 0;  /* NVS refuses the key */
    refused += wrap_nvs_del("k") != 0;                                  /* ok */
    refused += wrap_nvs_del("k") != 0;                                  /* key not found */
    rg_rc = refused;
    rg_in_region_after = espm_registry_in_region ? espm_registry_in_region(sim_cur) : false;
    rg_returned = true;
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

CASE(lifecycle_region_is_open_during_every_nvs_call_and_closed_at_every_return) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    a->fn = rg_all_calls_task;
    rg_in_region_after = true;
    rg_arm(NULL);
    sim_run(a);
    rg_disarm();

    EXPECT(rg_returned && rg_rc == 4, "precondition: the seven calls did not answer as planned (%d refused, expected 4; returned=%d)", rg_rc, (int)rg_returned);
    EXPECT(rg_calls == 7, "precondition: %d NVS call(s) reached the model, expected 7", rg_calls);
    EXPECT(rg_calls_in_region == rg_calls,
           "only %d of the %d NVS calls ran inside a region: the other ones can be killed with the NVS lock in their hands", rg_calls_in_region, rg_calls);
    EXPECT(!rg_in_region_after, "the task is still inside a region after the last call returned: a record left open keeps its module from ever being stopped");

    espm_err_t rc = espm_registry_unload("A");
    EXPECT(rc == ESPM_OK, "mod_stop after the calls answered %d, expected ESPM_OK", (int)rc);
    END;
}

/* ── a stop that meets the call only when its wait is over has no effect it does not carry through ─────────────────────────────────────────
 *
 * mod_stop looks for a task inside a call at its start and refuses (BUSY) before it acts. A task that enters one DURING the wait that mod_stop gives it, and is still
 * inside when the wait is over, used to make the stop answer BUSY after the USB detach, the release of the watchdog slot and the notification: the module was alive,
 * unwatched and without its device. The module here is a coroutine that never reads the stop and calls NVS on its third pass, inside the wait. */

static bool rl_release, rl_counting;
static int  rl_passes, rl_usb_calls;

static void rl_usb_hook(const char *name) { (void)name; rl_usb_calls++; }

static void rl_stay_inside(void)                    /* inside the NVS call of the main task: it stays there until the case lets it go */
{
    while (!rl_release) sim_yield();
}

static int rl_entry(espm_sys_t *sys, int cmd, void *arg)
{
    (void)sys; (void)arg;
    if (cmd == ESPM_CMD_EXEC) {
        for (;;) {
            if (rl_counting && ++rl_passes == 3) {
                rg_rc = wrap_nvs_set("k", "v", 1);
                rg_returned = true;
            }
            sim_yield();
        }
    }
    return 0;
}

CASE(lifecycle_region_stop_that_meets_the_call_late_has_no_effect_it_does_not_carry_through) {
    sim_run_main_tasks = true;
    g_entry = rl_entry;
    rl_release = rl_counting = false;
    rl_passes = rl_usb_calls = 0;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_coroutines = true;
    sim_task_t *a = load_mod("A", 5000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    g_usb_hook = rl_usb_hook;
    rg_arm(rl_stay_inside);
    rl_counting = true;

    espm_err_t rc = espm_registry_unload("A");
    sim_coroutines = false;
    g_usb_hook = NULL;

    espm_registry_entry_t e;
    const bool known = entry_info("A", &e);
    EXPECT(rg_calls_in_region == 1, "precondition: the task did not enter its NVS call, as a region, during the wait of mod_stop (%d of %d calls)", rg_calls_in_region, rg_calls);
    EXPECT(known, "precondition: A is not registered after the stop: it was freed under a task that was inside a call");
    if (!known) END;
    EXPECT(rc == RG_ERR_BUSY && e.dying,
           "mod_stop answered %d and left the module %s: the stop has acted but the module is still listed, so BUSY (under way) and dying", (int)rc, e.dying ? "dying" : "alive");
    EXPECT(sim_forced_deletes == 0 && a->alive, "mod_stop deleted %d task(s) inside an NVS call", sim_forced_deletes);

    rl_release = true;
    sim_run(a);                                         /* the task comes out of the call */
    EXPECT(!rg_returned, "the task went back into the code of its module after the call, though the stop had been decided");
    run_reaper();
    EXPECT(!a->alive && !entry_info("A", &e), "the task did not end, or the module is still registered, after the task left the call");
    EXPECT(g_unload_calls == 1, "the module was freed %d time(s), expected once", g_unload_calls);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    END;
}

/* ── a main task still inside the call 301 s after its module was taken down: nothing is freed under it, and it ends at the exit ───────────
 *
 * A killer turned away from the main task of a module (a fault of another task of the module, the kill path) leaves the module dying and nothing on the
 * task. 301 s later the task is still inside the call: the bound has passed and the protection with it, and the last context of the module comes out. The
 * module must not be freed under the task; when the task leaves it does not go back into the code of its module, it ends, and the module is freed once.
 * The first version of the regions kept a note on the task that was lost at the bound: the module was freed under the task, or the task went back into the code of a
 * module that had been taken down. */

static int rg_freed_after_the_bound;

static void rg_take_down_and_outlast_the_bound(void)
{
    sim_cur = sim_find("dispatcher");
    espm_registry_on_module_killed("A", NULL);          /* a fault of another task of A: its main task is inside the call and is turned away */
    sim_now += ESPM_REGION_MAX_MS + 1000;               /* 301 s later the task is still inside the call: the region has lapsed */
    espm_registry_leave("A");                           /* the command the dispatcher had accepted ends: the last context of the module out */
    rg_freed_after_the_bound = g_unload_calls;
}

CASE(lifecycle_region_main_task_inside_301s_after_the_takeover_keeps_its_module_and_ends_at_the_exit) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    EXPECT(espm_registry_enter("A"), "precondition: the dispatcher could not borrow the module (a command was accepted)");
    a->fn = rg_main_task;
    rg_freed_after_the_bound = -1;
    rg_arm(rg_take_down_and_outlast_the_bound);
    sim_run(a);
    rg_disarm();

    espm_registry_entry_t e;
    EXPECT(rg_calls_in_region == 1, "precondition: the task was not inside a region during its NVS call (%d of %d calls)", rg_calls_in_region, rg_calls);
    EXPECT(sim_forced_deletes == 0, "the takeover turned away by the region deleted %d task(s) from outside", sim_forced_deletes);
    EXPECT(rg_freed_after_the_bound == 0,
           "the module was freed %d time(s) 301 s after its main task entered an NVS call, while that task was still inside it: it would come back into freed text",
           rg_freed_after_the_bound);
    EXPECT(!rg_returned,
           "the task went back into the code of its module after the call, 301 s after the module had been taken down: nothing ended it");
    run_reaper();                                       /* the task left the region through the path of a fault: it is parked, and espm_reap ends it */
    EXPECT(!a->alive, "the task did not end when it left the call: its module had been taken down");
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    EXPECT(!entry_info("A", &e) && g_unload_calls == 1, "the module was not freed exactly once after the exit (%d free(s))", g_unload_calls);
    END;
}

/* A main task that never polls should_exit(): a loop of NVS calls. The stop turned away by BUSY is kept; once the wait is over the next call it leaves is its last. */
static int rv_loops;
static void rv_loop_main(void *arg)
{
    (void)arg;
    for (int i = 0; i < 6; i++) {
        (void)wrap_nvs_set("k", "v", 1);
        rv_loops++;
        sim_now += 300;
    }
    rg_returned = true;
}
CASE(lifecycle_region_busy_stop_ends_a_main_that_never_polls_at_a_later_call) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    if (!a) END;
    a->fn = rv_loop_main;
    rv_loops = 0;
    rg_returned = false;
    rg_stop_rc = ESPM_OK;
    rg_arm(rg_stop_inside);
    sim_run(a);
    rg_disarm();
    espm_registry_entry_t e;
    EXPECT((int)rg_stop_rc == RG_ERR_BUSY, "precondition: stop answered %d, not BUSY", (int)rg_stop_rc);
    EXPECT(rv_loops >= 1 && rv_loops < 6 && !rg_returned, "the loop was not ended by the pending stop (%d pass(es) of 6, returned=%d)", rv_loops, (int)rg_returned);
    run_reaper();
    EXPECT(!entry_info("A", &e) && g_unload_calls == 1, "the module is still listed or was freed %d time(s) after its loop was ended", g_unload_calls);
    END;
}

/* A stop turned away by BUSY is not a kill:: a well-written main polls should_exit() after its NVS call and runs its own cleanup (its STOP). */
static volatile bool rv_cleanup_ran;
static void rv_main_task(void *arg)
{
    (void)arg;
    rg_rc = wrap_nvs_set("k", "v", 1);
    rg_returned = true;
    if (espm_registry_should_exit()) { rv_cleanup_ran = true; return; }
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}
CASE(lifecycle_region_busy_stop_lets_a_polling_main_run_its_stop) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    if (!a) END;
    a->fn = rv_main_task;
    rv_cleanup_ran = false;
    rg_stop_rc = ESPM_OK;
    rg_arm(rg_stop_inside);
    sim_run(a);
    rg_disarm();
    EXPECT((int)rg_stop_rc == RG_ERR_BUSY, "precondition: stop answered %d, not BUSY", (int)rg_stop_rc);
    EXPECT(rv_cleanup_ran, "the main polled should_exit() correctly but never got back from nvs_set: its cleanup/STOP did not run (returned=%d alive=%d)", (int)rg_returned, (int)a->alive);
    END;
}
