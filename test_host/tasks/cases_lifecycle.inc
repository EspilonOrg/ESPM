/* SPDX-License-Identifier: MIT */
/*
 * Group "lifecycle": the life of a module in the registry, from mod_load to the deletion of its tasks.
 *
 *   - a task the registry deletes must not die inside a lock of ESPM's: the registry's s_mutex, or the watchdog's. A module task takes
 *       both in a loop (should_exit(), the checkpoint of delay_ms, watchdog_feed()), and a FreeRTOS mutex held by a deleted task is held for
 *       good: the next command that needs it, mod_list for one, waits for ever and the board goes deaf with the TCP keepalive answering.
 *       The cases below delete a task that "loops on" those locks (sim.h, loops_on) by each of the three killers: the watchdog's kill path,
 *       the force-delete of mod_stop, and the kill of the children that did not leave.
 *   - the kill path looks at the task, then deletes it, and the task may leave by itself in between: its handle is then a TCB waiting
 *       to be reclaimed, or reclaimed. The delete looks again, in the same hold, and leaves it alone.
 *   - the kill path used to clear entry->task before the delete, so the task belonged to no module any more and should_exit() answered
 *       false to it: it could not see that it was being taken down.
 *   - mod_load runs on a task of its own and mod_stop on the dispatcher. A stop that arrived while the loader was filling the slot freed
 *       the module under it: a task without an entry, or a failed load that wiped the module which had taken the slot. A slot that is still
 *       loading is not stopped. (The two cases that failed before the fix are the regression guards.)
 *   - mod_stop used to sleep 100 ms and look once, while should_exit() read a flag that mod_stop sets only after that look: a main task
 *       whose loop is `while (!should_exit()) { ...; delay_ms(n); }` could not see the stop, was deleted at every mod_stop, and its STOP never
 *       ran. The stop is now visible at once and the wait is polled and bounded. These cases run the module as a coroutine (sim.h), so the
 *       real tail of the task (STOP, the clearing of entry->task, the end) runs after the loop leaves.
 *
 * The model has no preemption, so each case says WHERE the other context arrives (a hook of the model, see main.c and sim.h). What the
 * cases prove is the order of operations, never the odds that a real core falls into the window: a bench run measured 1 freeze in 18
 * expiries, and these cases make the window certain instead.
 */

/* The lock numbering of the model: sim_mutex_nth(0) is the registry's s_mutex (created first by espm_registry_init), (1) the watchdog's. */
static void lc_loops_on_the_locks(sim_task_t *t)
{
    t->loops_on[0] = (struct sim_mutex *)sim_mutex_nth(0);
    t->loops_on[1] = (struct sim_mutex *)sim_mutex_nth(1);
}

static void lc_kid(void *arg)
{
    (void)arg;
    wrap_task_exit();           /* never returns */
}

static int g_lc_stop_calls;

/* A module that counts its STOP. */
static int lc_entry(espm_sys_t *sys, int cmd, void *arg)
{
    (void)sys; (void)arg;
    if (cmd == ESPM_CMD_STOP) g_lc_stop_calls++;
    return 0;
}

/* The command that follows a kill: mod_list on the dispatcher takes s_mutex. The runner fails any case whose model met a lock it cannot
 * schedule, which is exactly what a lock held by a dead task is. */
static void lc_next_command(void)
{
    espm_registry_entry_t all[ESPM_REGISTRY_MAX];
    (void)espm_registry_list(all, ESPM_REGISTRY_MAX);
}

#define LC_DEAD_HOLDING_MSG(who)                                                                                                    \
    who " deleted a task that was inside a lock of ESPM's: %d lock(s) stay taken by a dead task and the next command waits for ever"

/* ── The watchdog's kill path ─────────────────────────────────────────── */

CASE(lifecycle_watchdog_kill_does_not_leave_a_lock_with_a_dead_task) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    EXPECT(sim_mutex_nth(1) != NULL, "precondition: the watchdog has no mutex of its own");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    lc_loops_on_the_locks(a);                           /* its loop polls should_exit() and feeds nothing */

    sim_now += 2000;                                    /* silent for two seconds: its watchdog is due */
    wd_cycle(1);                                        /* expiry, grace window, kill path */

    EXPECT(sim_forced_deletes == 1, "precondition: the kill path deleted %d task(s), expected the one of A", sim_forced_deletes);
    EXPECT(!a->alive, "the task of A was not deleted");
    EXPECT(sim_died_holding == 0, LC_DEAD_HOLDING_MSG("the watchdog's kill path"), sim_died_holding);
    lc_next_command();
    END;
}

/* ── mod_stop's force-delete ──────────────────────────────────────────── */

CASE(lifecycle_stop_force_delete_does_not_leave_a_lock_with_a_dead_task) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    lc_loops_on_the_locks(a);

    espm_err_t rc = espm_registry_unload("A");

    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(sim_forced_deletes == 1, "precondition: mod_stop deleted %d task(s), expected the one of A", sim_forced_deletes);
    EXPECT(sim_died_holding == 0, LC_DEAD_HOLDING_MSG("mod_stop"), sim_died_holding);
    lc_next_command();
    END;
}

/* ── The kill of the children that did not leave ──────────────────────── */

CASE(lifecycle_child_kill_does_not_leave_a_lock_with_a_dead_task) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc_kid = wrap_task_create(lc_kid, "kid", 2048, NULL, 5);
    sim_cur = disp;
    sim_task_t *kid = sim_find("kid");
    EXPECT(rc_kid == 0 && kid, "precondition: the child was not created (rc=%d)", rc_kid);
    if (!kid) END;
    lc_loops_on_the_locks(kid);                         /* it polls should_exit() in a loop and never leaves */

    espm_err_t rc = espm_registry_unload("A");

    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(!kid->alive, "the child that did not leave was not deleted");
    EXPECT(sim_died_holding == 0, LC_DEAD_HOLDING_MSG("the kill of the children"), sim_died_holding);
    lc_next_command();
    END;
}

/* ── The task leaves by itself between the look and the delete ────────── */

static sim_task_t *g_lc_a;

/* The kill path has decided that A is its to take down and has photographed its task; the USB hook is the next thing it does, and the
 * task, which got the watchdog's soft-kill notification, finishes its STOP and leaves: it clears entry->task under the lock and ends. */
static void lc_task_leaves_by_itself(const char *name)
{
    if (strcmp(name, "A")) return;
    g_usb_hook = NULL;
    sim_run(g_lc_a);
}

CASE(lifecycle_kill_does_not_delete_a_task_that_left_by_itself) {
    sim_run_main_tasks = true;
    g_entry = lc_entry;
    g_lc_stop_calls = 0;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_coroutines = true;                              /* A must be able to go on from the wait for its notification */
    g_lc_a = load_mod("A", 1000);
    sim_coroutines = false;                             /* ... but only when this case says so, not at every sleep */
    EXPECT(g_lc_a != NULL, "module A did not load");
    if (!g_lc_a) END;

    sim_now += 2000;
    g_usb_hook = lc_task_leaves_by_itself;
    wd_cycle(1);
    g_usb_hook = NULL;

    espm_registry_entry_t e;
    EXPECT(g_lc_stop_calls == 1, "precondition: the STOP of A ran %d times, expected once (the task did not leave by itself)", g_lc_stop_calls);
    EXPECT(sim_stale_delete == 0,
           "the kill path deleted the handle of a task that had already left: %d delete(s) of a task that no longer exists", sim_stale_delete);
    EXPECT(sim_forced_deletes == 0, "the kill path deleted %d live task(s), expected none (A left by itself)", sim_forced_deletes);
    EXPECT(!entry_info("A", &e), "A is still registered after the kill path finished");
    EXPECT(g_unload_calls == 1, "the loader was asked to free the module %d times, expected once", g_unload_calls);
    END;
}

/* ── The task keeps resolving to its module until it is deleted ───────── */

static bool g_lc_seen_stop;

/* The kill path has marked the module dying and is about to delete its task. The task, still running, asks should_exit(). */
static void lc_task_asks_should_exit(const char *name)
{
    if (strcmp(name, "A")) return;
    g_usb_hook = NULL;
    sim_task_t *back = sim_cur;
    sim_cur = g_lc_a;
    g_lc_seen_stop = espm_registry_should_exit();
    sim_cur = back;
}

CASE(lifecycle_kill_path_leaves_the_task_able_to_see_the_stop) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    g_lc_a = load_mod("A", 1000);
    EXPECT(g_lc_a != NULL, "module A did not load");
    if (!g_lc_a) END;

    sim_now += 2000;
    g_lc_seen_stop = false;
    g_usb_hook = lc_task_asks_should_exit;
    wd_cycle(1);
    g_usb_hook = NULL;

    EXPECT(!g_lc_a->alive, "precondition: the task of A was not deleted");
    EXPECT(g_lc_seen_stop,
           "should_exit() answered false to the task of A while the kill path was taking it down: the task belonged to no module any more");
    END;
}

/* ── A polling task sees the stop, leaves by itself and runs its STOP ─── */

/* The main task of a library-style module: the loop its documentation presents as the norm, with the sleep as a yield of the model. */
static int lc_polling_entry(espm_sys_t *sys, int cmd, void *arg)
{
    (void)sys; (void)arg;
    if (cmd == ESPM_CMD_EXEC) {
        while (!espm_registry_should_exit()) sim_yield();
    }
    if (cmd == ESPM_CMD_STOP) g_lc_stop_calls++;
    return 0;
}

CASE(lifecycle_stop_lets_a_polling_task_leave_and_run_its_stop) {
    sim_run_main_tasks = true;
    g_entry = lc_polling_entry;
    g_lc_stop_calls = 0;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_coroutines = true;                              /* from here every sleep of the dispatcher gives the task a pass of its loop */
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    espm_err_t rc = espm_registry_unload("A");
    sim_coroutines = false;

    espm_registry_entry_t e;
    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(g_lc_stop_calls == 1,
           "the STOP of A ran %d time(s), expected once: the task polling should_exit() did not see the stop before mod_stop deleted it",
           g_lc_stop_calls);
    EXPECT(sim_forced_deletes == 0,
           "mod_stop deleted %d task(s) that were polling should_exit(): they were not given the chance to leave", sim_forced_deletes);
    EXPECT(!a->alive, "the task of A is still alive");
    EXPECT(!entry_info("A", &e), "A is still registered after mod_stop");
    EXPECT(g_unload_calls == 1, "the loader was asked to free the module %d times, expected once", g_unload_calls);
    END;
}

/* ── A task that never looks at the stop is still deleted, after a bounded wait ── */

static int lc_deaf_entry(espm_sys_t *sys, int cmd, void *arg)
{
    (void)sys; (void)arg;
    if (cmd == ESPM_CMD_EXEC) {
        for (;;) sim_yield();                           /* a loop that never asks should_exit() */
    }
    if (cmd == ESPM_CMD_STOP) g_lc_stop_calls++;
    return 0;
}

CASE(lifecycle_stop_wait_is_bounded_and_then_deletes) {
    sim_run_main_tasks = true;
    g_entry = lc_deaf_entry;
    g_lc_stop_calls = 0;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_coroutines = true;
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    uint32_t t0 = sim_now;
    espm_err_t rc = espm_registry_unload("A");
    uint32_t waited = sim_now - t0;
    sim_coroutines = false;

    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(sim_forced_deletes == 1, "mod_stop deleted %d task(s), expected the one that never left", sim_forced_deletes);
    EXPECT(!a->alive, "the task that never left was not deleted");
    EXPECT(g_lc_stop_calls == 0, "the STOP of a task that never left ran %d time(s)", g_lc_stop_calls);
    EXPECT(waited >= 300, "mod_stop waited %u ms for a task that never leaves: a loop that polls every 100 ms gets fewer than 3 passes",
           (unsigned)waited);
    EXPECT(waited <= 1000, "mod_stop waited %u ms for a task that never leaves: the wait is not bounded as designed", (unsigned)waited);
    END;
}

/* ── mod_stop while mod_load is inside the ELF load of the same name ──── */

static espm_err_t g_lc_stop_rc;

/* The operator's mod_stop A, on the dispatcher, at the moment the loader (load_task) is inside the load of A's ELF. */
static void lc_stop_a_during_the_load(void)
{
    sim_task_t *loader = sim_cur;
    sim_cur = sim_find("dispatcher");
    g_lc_stop_rc = espm_registry_unload("A");
    sim_cur = loader;
}

CASE(lifecycle_stop_during_load_is_refused) {
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *disp = sim_cur, *lt = sim_new_task("mod_load");
    sim_cur = lt;
    g_unload_calls = 0;
    g_lc_stop_rc = ESPM_OK;
    g_load_hook = lc_stop_a_during_the_load;
    espm_err_t rc = load_cfg("A", 0, ESPM_CORE_ANY);
    sim_cur = disp;

    espm_registry_entry_t e;
    sim_task_t *a = sim_find("A");
    EXPECT(g_lc_stop_rc != ESPM_OK, "mod_stop A during the load returned ESPM_OK: it took the module the loader was filling");
    EXPECT(g_unload_calls == 0, "the module was freed %d time(s) while the loader was filling it", g_unload_calls);
    EXPECT(rc == ESPM_OK, "mod_load A returned %d", (int)rc);
    EXPECT(entry_info("A", &e), "mod_load A returned ESPM_OK for a module the registry no longer holds");
    EXPECT(a && a->alive, "precondition: the task of A was not created");

    /* Once the load is over the stop works as before. */
    espm_err_t rc2 = espm_registry_unload("A");
    EXPECT(rc2 == ESPM_OK, "mod_stop A after the load returned %d: a module that finished loading cannot be stopped", (int)rc2);
    EXPECT(!entry_info("A", &e), "A is still registered after the stop that followed its load");
    END;
}

/* ... and the stop is followed by another mod_load, then the load of A fails: only A's slot may be given back. */
static void lc_stop_a_load_b_then_a_fails(void)
{
    lc_stop_a_during_the_load();
    (void)load_cfg("B", 0, ESPM_CORE_ANY);              /* another mod_load takes the first empty slot: A's, if the stop freed it */
    g_load_rc = ESPM_ERR_INVALID;                       /* then A's own ELF load fails */
}

CASE(lifecycle_failed_load_leaves_the_module_that_took_a_slot) {
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *disp = sim_cur, *lt = sim_new_task("mod_load");
    sim_cur = lt;
    g_load_hook = lc_stop_a_load_b_then_a_fails;
    espm_err_t rc = load_cfg("A", 0, ESPM_CORE_ANY);
    g_load_rc = ESPM_OK;
    sim_cur = disp;

    espm_registry_entry_t e;
    sim_task_t *b = sim_find("B");
    EXPECT(rc != ESPM_OK, "precondition: the load of A was to fail (rc=%d)", (int)rc);
    EXPECT(b && b->alive, "precondition: the task of B does not exist");
    EXPECT(entry_info("B", &e), "B has a task and is gone from the registry: the failed load of A wiped the slot B had taken");
    EXPECT(!entry_info("A", &e), "A is registered after its load failed");
    END;
}

/* ── The module is taken down while it initialises ────────────────────── */

/* INIT of A faults: the panic path takes the module over and frees it, on the task's own context, before the loader has looked again. */
static int lc_dies_in_init_entry(espm_sys_t *sys, int cmd, void *arg)
{
    (void)sys; (void)arg;
    if (cmd == ESPM_CMD_INIT) espm_registry_on_module_killed("A", NULL);
    return 0;
}

CASE(lifecycle_load_reports_a_module_taken_down_during_init) {
    sim_run_main_tasks = true;
    g_entry = lc_dies_in_init_entry;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");

    espm_err_t rc = load_cfg("A", 0, ESPM_CORE_ANY);

    espm_registry_entry_t e;
    EXPECT(!entry_info("A", &e), "precondition: A is still registered after its INIT faulted");
    EXPECT(rc != ESPM_OK, "mod_load A returned ESPM_OK for a module that was taken down during its INIT and no longer exists");
    END;
}

/* ── Two cores: the victim runs on the OTHER core until that core serves the yield request ──
 *
 * vTaskDelete() of a task that runs on the other core lists it as deleted, asks that core to swap it out and returns (ESP-IDF v5.3.2,
 * tasks.c:1413, see delete_module_task_locked). The victim polls should_exit() in a tight loop; the kill path holds s_mutex and the watchdog's
 * lock, so the victim cannot be inside them at the delete, but a lock the kill path gives back before the victim is off its core is taken by
 * it, and the swap-out then leaves it held by a task that never runs again. The three killers, as above, with the victim on the other core
 * and the request served one tick of the deleting task's sleep later. */

#define LC_WINDOW_MSG(who)                                                                                                         \
    who " gave a lock back while the task it deleted still ran on the other core: %d lock(s) stay taken by a dead task and the next command waits for ever"

CASE(lifecycle_watchdog_kill_waits_for_a_victim_on_the_other_core) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    lc_loops_on_the_locks(a);
    a->other_core = true;
    sim_ipi_ticks = 1;

    sim_now += 2000;
    wd_cycle(2);                                        /* expiry, grace window, kill path (one more sleep: the wait for the other core) */

    EXPECT(sim_forced_deletes == 1, "precondition: the kill path deleted %d task(s), expected the one of A", sim_forced_deletes);
    EXPECT(!a->alive, "the task of A was not deleted");
    EXPECT(sim_died_holding == 0, LC_WINDOW_MSG("the watchdog's kill path"), sim_died_holding);
    lc_next_command();
    END;
}

CASE(lifecycle_stop_force_delete_waits_for_a_victim_on_the_other_core) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    lc_loops_on_the_locks(a);
    a->other_core = true;
    sim_ipi_ticks = 1;

    espm_err_t rc = espm_registry_unload("A");

    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(sim_forced_deletes == 1, "precondition: mod_stop deleted %d task(s), expected the one of A", sim_forced_deletes);
    EXPECT(sim_died_holding == 0, LC_WINDOW_MSG("mod_stop"), sim_died_holding);
    lc_next_command();
    END;
}

CASE(lifecycle_child_kill_waits_for_a_victim_on_the_other_core) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc_kid = wrap_task_create(lc_kid, "kid", 2048, NULL, 5);
    sim_cur = disp;
    sim_task_t *kid = sim_find("kid");
    EXPECT(rc_kid == 0 && kid, "precondition: the child was not created (rc=%d)", rc_kid);
    if (!kid) END;
    lc_loops_on_the_locks(kid);
    kid->other_core = true;
    sim_ipi_ticks = 1;

    espm_err_t rc = espm_registry_unload("A");

    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(!kid->alive, "the child that did not leave was not deleted");
    EXPECT(sim_died_holding == 0, LC_WINDOW_MSG("the kill of the children"), sim_died_holding);
    lc_next_command();
    END;
}

/* ── A fault in module code on a task the firmware lent to the module ──
 *
 * The firmware's command worker runs a module's handler on a task of its own, after espm_registry_set_borrower(). When the handler faults,
 * the exception trampoline (espm_panic.c) takes the module over and used to delete the task it runs on, whatever it was: the worker, which
 * ESPM did not create and whose handle the firmware keeps and deletes again when it recycles a stuck worker (a double delete). The trampoline
 * cannot be built on the host; it is now one call, espm_registry_fault_exit(), and these cases make that call from the faulting task. On a
 * tree that does not have it they make the two calls the trampoline made before (on_module_killed, then vTaskDelete(NULL)): that is how
 * they fail on 270017f. */

#if __has_include("espm_registry_priv.h")
#include "espm_registry_priv.h"
#define LC_HAVE_FAULT_EXIT 1
#endif

static void lc_trampoline(const char *name)
{
    sim_cur->in_trampoline = true;                      /* from here the model counts the locks this task takes */
#ifdef LC_HAVE_FAULT_EXIT
    espm_registry_fault_exit(name);
#else
    espm_registry_on_module_killed(name, NULL);
    vTaskDelete(NULL);
#endif
}

static void lc_lent_worker_faults(void *arg)
{
    (void)arg;
    espm_registry_set_borrower("dying");                /* the worker takes the borrow before it runs the handler */
    lc_trampoline("dying");                             /* the handler read NULL: the trampoline runs on this task */
}

CASE(lifecycle_fault_on_a_lent_task_suspends_it_and_deletes_nothing) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("dying", 0);
    EXPECT(a != NULL, "module did not load");
    if (!a) END;
    EXPECT(espm_registry_enter("dying"), "precondition: the dispatcher could not borrow the module (a command was accepted)");
    sim_task_t *w = sim_new_task("espm_cmdw");
    w->fn = lc_lent_worker_faults;

    sim_run(w);
    run_reaper();                                       /* espm_reap takes the module over; a tree from before it did that in the trampoline */

    espm_registry_entry_t e;
    EXPECT(entry_info("dying", &e) && e.dying, "precondition: the module was not taken over (the dispatcher is still inside: it stays, dying)");
    EXPECT(e.state != ESPM_STATE_ORPHANED, "the module is ORPHANED: nothing more is waited for, and the leave that follows the recycler no longer frees it");
    EXPECT(!a->alive && sim_forced_deletes == 1,
           "precondition: the takeover deleted %d task(s) of another context, expected only the main task of the module", sim_forced_deletes);
    EXPECT(w->alive, "the trampoline deleted the task the firmware lent to the module: ESPM deleted a task it did not create, and the firmware keeps its handle");
    EXPECT(w->suspended && sim_suspended == 1,
           "the lent task was not suspended (%d suspend(s)): it is neither deleted nor kept from running on", sim_suspended);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    END;
}

static void lc_main_task_faults(void *arg) { (void)arg; lc_trampoline("dying"); }
static void lc_child_faults(void *arg)     { (void)arg; lc_trampoline("dying"); }

CASE(lifecycle_fault_on_a_main_or_child_task_still_deletes_it) {
    /* The module's own main task faults: ESPM created it, ESPM deletes it. */
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("dying", 0);
    EXPECT(a != NULL, "module did not load");
    if (!a) END;
    a->fn = lc_main_task_faults;
    sim_run(a);
    run_reaper();                                       /* the trampoline parked the task; espm_reap deletes it */

    espm_registry_entry_t e;
    EXPECT(!a->alive, "the faulting main task of a module was not deleted");
    EXPECT(sim_suspended == 1, "%d task(s) suspended, expected the one the trampoline parked for espm_reap", sim_suspended);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    EXPECT(!entry_info("dying", &e), "the module is still registered after its main task faulted with nobody inside");

    /* A child the module created with task_create faults: ESPM created it, ESPM deletes it. */
    sim_reset();
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init (second world)");
    a = load_mod("dying", 0);
    EXPECT(a != NULL, "module did not load (second world)");
    if (!a) END;
    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc_kid = wrap_task_create(lc_kid, "kid", 2048, NULL, 5);
    sim_cur = disp;
    sim_task_t *kid = sim_find("kid");
    EXPECT(rc_kid == 0 && kid, "precondition: the child was not created (rc=%d)", rc_kid);
    if (!kid) END;
    kid->fn = lc_child_faults;
    sim_run(kid);
    run_reaper();

    EXPECT(!kid->alive, "the faulting child of a module was not deleted");
    EXPECT(sim_suspended == 1, "%d task(s) suspended, expected the one the trampoline parked for espm_reap", sim_suspended);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    END;
}

/* ── ESPM_ERR_BUSY, and the way the firmware removes the task it lent ──
 *
 * A stop refused because mod_load has not finished with the module answered ESPM_ERR_REGISTRY, the code of a registry that is full or a
 * name in use; it answers ESPM_ERR_BUSY (-13) now. The number is written out so that this file also builds against the tree from before the
 * enumerator existed. And the firmware removes the worker it lent with espm_registry_recycle_borrower() instead of deleting the handle
 * itself; on a tree without it the cases do what the recycler did (vTaskDelete of the handle, then clear_borrower). */

#define LC_ERR_BUSY (-13)

CASE(lifecycle_stop_during_load_returns_busy) {
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *disp = sim_cur, *lt = sim_new_task("mod_load");
    sim_cur = lt;
    g_lc_stop_rc = ESPM_OK;
    g_load_hook = lc_stop_a_during_the_load;
    (void)load_cfg("A", 0, ESPM_CORE_ANY);
    sim_cur = disp;

    EXPECT((int)g_lc_stop_rc == LC_ERR_BUSY,
           "mod_stop A during the load answered %d, expected ESPM_ERR_BUSY (%d): the module is not stopped now and the stop can be asked again",
           (int)g_lc_stop_rc, LC_ERR_BUSY);
    END;
}

extern espm_err_t espm_registry_recycle_borrower(const char *name, TaskHandle_t task) __attribute__((weak));

static espm_err_t lc_recycle(const char *name, TaskHandle_t task)
{
    if (espm_registry_recycle_borrower) return espm_registry_recycle_borrower(name, task);
    vTaskDelete(task);                                  /* what components/comm/process.c did: delete the handle ... */
    espm_registry_clear_borrower(name);                 /* ... then clear the borrower */
    return ESPM_OK;
}

CASE(lifecycle_reaping_a_suspended_borrower_deletes_it_once) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("dying", 0);
    EXPECT(a != NULL, "module did not load");
    if (!a) END;
    EXPECT(espm_registry_enter("dying"), "precondition: the dispatcher could not borrow the module (a command was accepted)");
    sim_task_t *w = sim_new_task("espm_cmdw");
    w->fn = lc_lent_worker_faults;
    sim_run(w);                                         /* the handler faults on the worker: the trampoline parks it */
    run_reaper();                                       /* espm_reap takes the module over and leaves the worker to the recycler */
    const int forced_before = sim_forced_deletes;

    espm_err_t rc  = lc_recycle("dying", w);            /* the firmware finds the worker stuck and removes it ... */
    espm_registry_leave("dying");                       /* ... and gives back the borrow the dispatcher took */
    espm_err_t rc2 = lc_recycle("dying", w);            /* the same handle asked again */

    espm_registry_entry_t e;
    EXPECT(rc == ESPM_OK, "the recycler answered %d for the borrower it had to remove", (int)rc);
    EXPECT(sim_stale_delete == 0,
           "a task that no longer existed was deleted %d time(s): the trampoline had already deleted the worker the firmware then deleted again",
           sim_stale_delete);
    EXPECT(sim_forced_deletes - forced_before == 1, "the worker was deleted %d time(s) by the recycler, expected once", sim_forced_deletes - forced_before);
    EXPECT(!w->alive, "the worker is still alive after the recycler");
    EXPECT(!entry_info("dying", &e) && g_unload_calls == 1,
           "the module was not freed exactly once when the borrow was given back (%d free(s))", g_unload_calls);
    EXPECT(rc2 == ESPM_ERR_NOT_FOUND, "the same handle asked again answered %d, expected ESPM_ERR_NOT_FOUND", (int)rc2);
    END;
}

CASE(lifecycle_recycle_borrower_answers_not_found_and_invalid) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    EXPECT(espm_registry_recycle_borrower != NULL,
           "espm_registry_recycle_borrower does not exist: the firmware can only delete the handle of the task it lent");
    if (!espm_registry_recycle_borrower) END;
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    sim_task_t *w = sim_new_task("espm_cmdw");

    EXPECT(espm_registry_recycle_borrower(NULL, w) == ESPM_ERR_INVALID, "a NULL name is not refused as invalid");
    EXPECT(espm_registry_recycle_borrower("", w) == ESPM_ERR_INVALID, "an empty name is not refused as invalid");
    EXPECT(espm_registry_recycle_borrower("A", NULL) == ESPM_ERR_INVALID, "a NULL task is not refused as invalid");
    EXPECT(espm_registry_recycle_borrower("A", sim_cur) == ESPM_ERR_INVALID, "the calling task can be recycled: it would delete itself");
    EXPECT(espm_registry_recycle_borrower("nobody", w) == ESPM_ERR_NOT_FOUND, "an unknown module is not answered as not found");
    EXPECT(espm_registry_recycle_borrower("A", w) == ESPM_ERR_NOT_FOUND, "a task that is not the borrower is not answered as not found");
    EXPECT(w->alive && sim_forced_deletes == 0, "a refused recycle deleted something (%d delete(s))", sim_forced_deletes);
    END;
}

/* ── The module is taken down during its INIT while somebody is inside it: its free is only deferred ──
 *
 * lifecycle_load_reports_a_module_taken_down_during_init covers the kill path that frees the module at once. When a borrower or a child is
 * inside, the free is left to the last one out, the entry stays (dying) and the slot did not change hands: mod_load answered ESPM_OK for it
 * and marked it RUNNING, though the commit that added the check announces ESPM_ERR_REGISTRY for a module taken down meanwhile. */

static int lc_dies_in_init_with_someone_inside(espm_sys_t *sys, int cmd, void *arg)
{
    (void)sys; (void)arg;
    if (cmd == ESPM_CMD_INIT) {
        (void)espm_registry_enter("A");                 /* a context is inside the module when it is taken down */
        espm_registry_on_module_killed("A", NULL);
    }
    return 0;
}

CASE(lifecycle_load_reports_a_death_that_is_only_deferred) {
    sim_run_main_tasks = true;
    g_entry = lc_dies_in_init_with_someone_inside;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");

    espm_err_t rc = load_cfg("A", 0, ESPM_CORE_ANY);

    espm_registry_entry_t e;
    EXPECT(entry_info("A", &e) && e.dying, "precondition: A was not left dying with someone inside (its free is not deferred)");
    EXPECT(rc == ESPM_ERR_REGISTRY,
           "mod_load A answered %d for a module taken down during its INIT whose free is only deferred, expected ESPM_ERR_REGISTRY (%d)",
           (int)rc, (int)ESPM_ERR_REGISTRY);
    END;
}

/* ── A stop that is refused must not have detached the USB device ──
 *
 * espm_registry_unload() ran the USB detach hook first, on the name alone, then decided. A stop of a module that does not exist, or that
 * another context is already freeing, had run the hook by the time it was refused. (A load that starts between the old look and the deciding
 * hold cannot be staged by the single-thread model: the two cases below cover the refusals it can reach.) */

static int g_lc_detach_calls;
static void lc_count_detach(const char *name) { (void)name; g_lc_detach_calls++; }

CASE(lifecycle_stop_of_an_unknown_module_detaches_nothing) {
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    g_lc_detach_calls = 0;
    g_usb_hook = lc_count_detach;
    espm_err_t rc = espm_registry_unload("nobody");
    g_usb_hook = NULL;

    EXPECT(rc == ESPM_ERR_NOT_FOUND, "mod_stop of an unknown module answered %d, expected ESPM_ERR_NOT_FOUND", (int)rc);
    EXPECT(g_lc_detach_calls == 0, "a stop that was refused ran the USB detach %d time(s): the refusal must come before any effect", g_lc_detach_calls);
    END;
}

static void lc_second_stop_during_the_free(void)
{
    (void)espm_registry_unload("A");                    /* another context stops A while the first is inside the free of its text */
}

CASE(lifecycle_stop_of_a_module_being_freed_detaches_only_once) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    g_lc_detach_calls = 0;
    g_usb_hook = lc_count_detach;
    g_unload_hook = lc_second_stop_during_the_free;
    espm_err_t rc = espm_registry_unload("A");
    g_usb_hook = NULL;

    EXPECT(rc == ESPM_OK, "mod_stop A returned %d", (int)rc);
    EXPECT(g_unload_calls == 1, "precondition: the module was freed %d time(s), expected once", g_unload_calls);
    EXPECT(g_lc_detach_calls == 1,
           "the USB detach ran %d time(s) for one module stopped by two contexts, expected once: the second stop found the module being freed and has nothing to detach",
           g_lc_detach_calls);
    END;
}

/* ── What mod_stop does BY NAME after its sleeps must not reach the module that took the slot ──
 *
 * mod_stop reads the slot, sleeps while the task stops (up to 500 ms), and only then drops the commands of the module, by name. A fault or a
 * watchdog expiry in that window frees the module and drops its commands (the kill path does), and another mod_load can take the slot under the
 * same name: the stop then dropped the commands of the NEW module, which the host's command registry resolves by name. */

static int         g_lc_unreg_calls;
static bool        g_lc_swapped;
static sim_task_t *g_lc_a2;

static void lc_count_unreg_of_a(const char *name) { if (!strcmp(name, "A")) g_lc_unreg_calls++; }

/* The first sleep of mod_stop: the task of A faults (the panic path frees the module, nobody is inside) and another mod_load takes the slot. */
static void lc_swap_a_during_the_wait(TickType_t ticks)
{
    (void)ticks;
    if (g_lc_swapped) return;
    g_lc_swapped = true;
    sim_task_t *back = sim_cur;
    sim_cur = g_lc_a;
    espm_registry_on_module_killed("A", NULL);
    sim_cur = back;
    g_lc_a2 = load_mod("A", 0);
}

CASE(lifecycle_stop_does_not_drop_the_commands_of_the_module_that_took_the_slot) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    g_lc_a = load_mod("A", 0);
    EXPECT(g_lc_a != NULL, "module A did not load");
    if (!g_lc_a) END;
    g_lc_unreg_calls = 0; g_lc_swapped = false; g_lc_a2 = NULL;
    g_cmd_unreg_hook = lc_count_unreg_of_a;
    sim_delay_hook = lc_swap_a_during_the_wait;

    espm_err_t rc = espm_registry_unload("A");

    sim_delay_hook = NULL;
    g_cmd_unreg_hook = NULL;
    espm_registry_entry_t e;
    EXPECT(g_lc_swapped && g_lc_a2 != NULL, "precondition: the slot did not change hands during the stop");
    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(g_unload_calls == 1, "precondition: the module that was stopped was freed %d time(s), expected once", g_unload_calls);
    EXPECT(g_lc_unreg_calls == 1,
           "the commands named A were dropped %d times, expected once (the kill path that freed the first A): mod_stop dropped them again after "
           "its sleeps, and by then the name was the new module's", g_lc_unreg_calls);
    EXPECT(entry_info("A", &e) && !e.dying && e.state != ESPM_STATE_EMPTY, "the module that took the slot was marked or lost by a stop that was not meant for it");
    EXPECT(g_lc_a2 && g_lc_a2->alive, "the task of the module that took the slot is gone");
    END;
}

/* ── The grace window of the watchdog serves a voluntary exit ──
 *
 * The watchdog marks the slot, notifies the task, waits ESPM_WD_KILL_GRACE_MS (200 ms) and only then tells the registry, which deletes the
 * task. The wait was meant to let a task leave by itself and run its STOP, but should_exit() answered false throughout: the registry sets
 * `dying` when the kill callback runs, after the wait. A module whose loop is `while (!should_exit())` had nothing to leave for, was deleted
 * at the end of the window, and its STOP never ran. The first half (the task keeps resolving to its module until it is deleted)
 * is the case lifecycle_kill_path_leaves_the_task_able_to_see_the_stop above; this is the other half. */
CASE(lifecycle_watchdog_grace_lets_a_polling_task_leave_and_run_its_stop) {
    sim_run_main_tasks = true;
    g_entry = lc_polling_entry;
    g_lc_stop_calls = 0;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_coroutines = true;                              /* from here every sleep of the watchdog gives the task a pass of its loop */
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_now += 2000;                                    /* silent for two seconds: its watchdog is due */
    wd_cycle(1);                                        /* expiry, grace window, kill path */
    sim_coroutines = false;

    espm_registry_entry_t e;
    EXPECT(g_lc_stop_calls == 1,
           "the STOP of A ran %d time(s), expected once: the task polling should_exit() did not see the expiry during the grace window of the watchdog",
           g_lc_stop_calls);
    EXPECT(sim_forced_deletes == 0,
           "the kill path deleted %d task(s) that were polling should_exit() and had a grace window to leave", sim_forced_deletes);
    EXPECT(!a->alive, "the task of A is still alive");
    EXPECT(!entry_info("A", &e), "A is still registered after its expiry");
    EXPECT(g_unload_calls == 1, "the loader was asked to free the module %d times, expected once", g_unload_calls);
    END;
}

/* The guard of the case above: a stop whose slot did not change still drops the commands of its module, once. */
/* ---- The trampoline notes the task, wakes espm_reap and suspends; espm_reap does the rest ----
 *
 * The trampoline of a task that faulted in module code stood on a stack the module chose and did everything: it took the registry's lock, took the
 * module over, deleted the module's other tasks and slept while the other core served those deletes. It now writes its handle and the name of its
 * module in a table, wakes espm_reap and suspends itself (espm_registry_fault_exit). espm_reap, a task of ESPM's, takes the module over and ends the
 * task with the locks and the barrier of every other delete. The model runs espm_reap when the case says so (run_reaper), which lets a case look at
 * the world between the two. A tree from before it has no such task: run_reaper does nothing there, and the cases that look at the trampoline alone
 * fail on it, which is their red. The others are guards of the new path (mutants: see the report). */

static void lc_child_of_a_faults(void *arg) { (void)arg; lc_trampoline("A"); }
static void lc_main_of_a_faults(void *arg)  { (void)arg; lc_trampoline("A"); }

/* Module A, its main task on the other core, and a child that is about to fault. Returns the child (NULL: the case is wrong). */
static sim_task_t *lc_a_with_a_faulting_child(sim_task_t **main_out)
{
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) return NULL;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc_kid = wrap_task_create(lc_kid, "kid", 2048, NULL, 4);
    sim_cur = disp;
    sim_task_t *kid = sim_find("kid");
    EXPECT(rc_kid == 0 && kid, "precondition: the child was not created (rc=%d)", rc_kid);
    if (!kid) return NULL;

    kid->fn = lc_child_of_a_faults;
    a->other_core = true;               /* the main task runs on the core the faulting child is not on ... */
    sim_ipi_ticks = 5;                  /* ... so a delete of it is served five ticks after the call (sim.h) */
    *main_out = a;
    return kid;
}

CASE(lifecycle_fault_exit_takes_no_lock_and_waits_for_nothing) {
    sim_task_t *a = NULL;
    sim_task_t *kid = lc_a_with_a_faulting_child(&a);
    if (!kid) END;
    lc_loops_on_the_locks(a);
    const int delays = sim_delay_count;

    sim_run(kid);                                       /* the trampoline of the child and nothing after it: espm_reap has not run */

    EXPECT(kid->alive && kid->suspended && sim_suspended == 1,
           "precondition: the trampoline did not park the faulting task (alive=%d suspended=%d, %d suspend(s)): the tree that ends the task inside the trampoline is the one this case fails",
           (int)kid->alive, (int)kid->suspended, sim_suspended);
    EXPECT(sim_takes_in_trampoline == 0,
           "the trampoline took a mutex %d time(s): the registry's or the watchdog's, on a stack the module chose, while a killer on the other core may hold it",
           sim_takes_in_trampoline);
    EXPECT(sim_delay_count == delays,
           "the trampoline slept %d time(s): it waited for the other core to serve a delete, on the stack of the module that faulted", sim_delay_count - delays);
    EXPECT(sim_forced_deletes == 0, "the trampoline deleted %d task(s) of another context", sim_forced_deletes);
    END;
}

CASE(lifecycle_fault_cleanup_by_the_reaper_waits_for_the_other_core) {
    sim_task_t *a = NULL;
    sim_task_t *kid = lc_a_with_a_faulting_child(&a);
    if (!kid) END;
    lc_loops_on_the_locks(a);
    sim_run(kid);
    const uint32_t t0 = sim_now;

    run_reaper();

    espm_registry_entry_t e;
    EXPECT(!kid->alive, "the faulted child was not deleted");
    EXPECT(!a->alive, "the main task of the module was not deleted");
    EXPECT(sim_died_holding == 0, LC_WINDOW_MSG("espm_reap"), sim_died_holding);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    EXPECT(!entry_info("A", &e) && g_unload_calls == 1, "the module was not freed exactly once (%d free(s))", g_unload_calls);
    EXPECT((uint32_t)(sim_now - t0) < 2000,
           "the cleanup took %u ticks: the test of the board leaves 2 s for the module to be gone", (unsigned)(sim_now - t0));
    lc_next_command();
    END;
}

CASE(lifecycle_fault_on_a_lent_task_is_left_to_the_recycler) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("dying", 0);
    EXPECT(a != NULL, "module did not load");
    if (!a) END;
    EXPECT(espm_registry_enter("dying"), "precondition: the dispatcher could not borrow the module (a command was accepted)");
    sim_task_t *w = sim_new_task("espm_cmdw");
    w->fn = lc_lent_worker_faults;

    sim_run(w);
    run_reaper();
    const int forced_after_reap = sim_forced_deletes;

    espm_registry_entry_t e;
    EXPECT(entry_info("dying", &e) && e.dying && e.state != ESPM_STATE_ORPHANED,
           "the module must stay dying and not orphaned until the recycler has removed the worker (state=%d)", entry_info("dying", &e) ? (int)e.state : -1);
    EXPECT(w->alive && w->suspended, "espm_reap deleted the task the firmware lent to the module, or left it running: the firmware keeps its handle");
    EXPECT(forced_after_reap == 1, "espm_reap deleted %d task(s), expected the main task of the module only", forced_after_reap);

    espm_err_t rc = lc_recycle("dying", w);
    espm_registry_leave("dying");

    EXPECT(rc == ESPM_OK, "the recycler answered %d for the worker it had to remove", (int)rc);
    EXPECT(!w->alive && sim_forced_deletes - forced_after_reap == 1,
           "the recycler deleted the worker %d time(s), expected once", sim_forced_deletes - forced_after_reap);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    EXPECT(!entry_info("dying", &e) && g_unload_calls == 1, "the module was not freed exactly once when the borrow was given back (%d free(s))", g_unload_calls);
    END;
}

CASE(lifecycle_fault_then_stop_before_the_reaper_touches_nothing_else) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    a->fn = lc_main_of_a_faults;
    sim_run(a);                                         /* the main task faults: parked, and noted for espm_reap */
    EXPECT(a->alive && a->suspended && sim_suspended == 1,
           "precondition: the trampoline did not park the faulting main task (alive=%d suspended=%d)", (int)a->alive, (int)a->suspended);

    (void)espm_registry_unload("A");                    /* mod_stop gets there first: it deletes the parked task and frees the module */
    sim_task_t *b = load_mod("A", 0);                   /* another module takes the slot, under the same name */
    EXPECT(b != NULL && b != a, "precondition: the name was not reused by another module");
    if (!b) END;
    const int unloads = g_unload_calls;
    const int stale   = sim_stale_delete;

    run_reaper();

    espm_registry_entry_t e;
    EXPECT(b->alive, "the module that took the slot lost its main task: espm_reap acted on a case that outlived its task");
    EXPECT(entry_info("A", &e) && !e.dying, "the module that took the slot, under the same name, was taken over by a fault that was not its own");
    EXPECT(g_unload_calls == unloads, "espm_reap freed %d module(s)", g_unload_calls - unloads);
    EXPECT(sim_stale_delete == stale, "espm_reap acted %d time(s) on a task that no longer exists", sim_stale_delete - stale);
    END;
}

/* ---- The takeover does not delete a main task that has faulted and is not parked yet ----
 *
 * The main task M and another task of the same module (here a child) fault a few microseconds apart, on two cores. The cases are in the table of the faulted tasks
 * in the order of their faults, so the child's is looked at first, and its takeover deletes the main task. M is noted but has not run vTaskSuspend(NULL): it is
 * between xTaskNotifyGive() and the suspend of its trampoline, on the other core, and a delete that gets there first is followed by the suspend of a deleted task.
 * The old trampoline took the registry's lock, so M waited, and a task that waits can be deleted; the present trampoline takes nothing. The model stops M inside
 * xTaskNotifyGive() (sim_notify_hook; M is a coroutine) and lets it finish only when espm_reap sleeps for its retry (sim_take_hook). */

extern int  sim_deleted_unparked;
extern void (*sim_notify_hook)(TaskHandle_t target);
extern void (*sim_take_hook)(void);

static bool        lc_m_may_fault;
static sim_task_t *lc_m_task;

static int lc_m_entry(espm_sys_t *sys, int cmd, void *arg)
{
    (void)sys; (void)arg;
    if (cmd == ESPM_CMD_EXEC) {
        while (!lc_m_may_fault) sim_yield();            /* the loop of a module; it faults when the case lets it */
        lc_trampoline("A");
    }
    return 0;
}

static void lc_kid_faults_a(void *arg) { (void)arg; lc_trampoline("A"); }

static void lc_pause_in_notify(TaskHandle_t target)
{
    if (sim_cur->coro && sim_cur->in_trampoline && target == (TaskHandle_t)sim_find("espm_reap")) sim_yield();
}

static void lc_finish_parking(void)
{
    sim_take_hook = NULL;                               /* once: espm_reap sleeps its retry, and the other core lets M run on to its suspend */
    sim_run(lc_m_task);
}

CASE(lifecycle_fault_takeover_waits_for_a_main_task_that_has_not_parked_yet) {
    sim_run_main_tasks = true;
    g_entry = lc_m_entry;
    lc_m_may_fault = false;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_coroutines = true;                              /* the main task is a coroutine, so that the model can stop it inside the notify of its trampoline */
    sim_task_t *a = load_mod("A", 0);
    sim_coroutines = false;                             /* the child runs inline */
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    lc_m_task = a;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc_kid = wrap_task_create(lc_kid, "kid", 2048, NULL, 4);
    sim_cur = disp;
    sim_task_t *kid = sim_find("kid");
    EXPECT(rc_kid == 0 && kid, "precondition: the child was not created (rc=%d)", rc_kid);
    if (!kid) END;
    kid->fn = lc_kid_faults_a;

    sim_run(kid);                                       /* the child faults first: its case takes the lower slot */
    sim_notify_hook = lc_pause_in_notify;
    lc_m_may_fault = true;
    sim_run(a);                                         /* then the main task: noted, espm_reap woken, and stopped before vTaskSuspend(NULL) */
    sim_notify_hook = NULL;
    EXPECT(a->alive && !a->suspended,
           "precondition: the main task is not between the notify and the suspend of its trampoline (alive=%d suspended=%d)", (int)a->alive, (int)a->suspended);
    EXPECT(kid->alive && kid->suspended, "precondition: the child did not park (alive=%d suspended=%d)", (int)kid->alive, (int)kid->suspended);

    sim_take_hook = lc_finish_parking;
    run_reaper();
    sim_take_hook = NULL;

    espm_registry_entry_t e;
    EXPECT(sim_deleted_unparked == 0,
           "the takeover deleted the main task %d time(s) before it had finished parking itself: its vTaskSuspend(NULL) would run on a deleted task", sim_deleted_unparked);
    EXPECT(!a->alive && !kid->alive, "the tasks of the module were not both ended (main alive=%d, child alive=%d)", (int)a->alive, (int)kid->alive);
    EXPECT(!entry_info("A", &e) && g_unload_calls == 1, "the module was not freed exactly once (%d free(s))", g_unload_calls);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    END;
}

/* The same window, met by the two other paths that delete a main task. The USB hook of the registry runs between the claim of a takeover and its delete of the main task, and
 * between the start of a stop and its wait: the main task faults there, and is noted without being parked. A takeover that ignored the answer of its delete freed the module
 * under the task; a stop that did not look deleted it on its way to vTaskSuspend(NULL). */

static void lc_fault_m_in_the_usb_hook(const char *name)
{
    (void)name;
    g_usb_hook = NULL;                                  /* once */
    sim_notify_hook = lc_pause_in_notify;
    lc_m_may_fault = true;
    sim_run(lc_m_task);                                 /* M faults now: noted, espm_reap woken, stopped before vTaskSuspend(NULL) */
    sim_notify_hook = NULL;
}

CASE(lifecycle_takeover_does_not_free_a_module_whose_main_task_has_not_parked_yet) {
    sim_run_main_tasks = true;
    g_entry = lc_m_entry;
    lc_m_may_fault = false;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_coroutines = true;
    sim_task_t *a = load_mod("A", 0);
    sim_coroutines = false;
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    lc_m_task = a;

    g_usb_hook = lc_fault_m_in_the_usb_hook;            /* between the claim of the takeover and its delete of the main task */
    espm_registry_on_module_killed("A", NULL);          /* a watchdog expiry, or the fault of another task of A: the takeover */
    g_usb_hook = NULL;

    espm_registry_entry_t e;
    EXPECT(a->alive && !a->suspended,
           "precondition: the main task is not between the notify and the suspend of its trampoline (alive=%d suspended=%d)", (int)a->alive, (int)a->suspended);
    EXPECT(sim_deleted_unparked == 0,
           "the takeover deleted the main task %d time(s) before it had finished parking itself: its vTaskSuspend(NULL) would run on a deleted task", sim_deleted_unparked);
    EXPECT(g_unload_calls == 0, "the module was freed %d time(s) under a main task that is on its way to the suspend of its trampoline", g_unload_calls);
    EXPECT(entry_info("A", &e) && e.dying, "the module is gone, or not dying, after a takeover that could not delete its main task yet");

    sim_take_hook = lc_finish_parking;
    run_reaper();                                       /* the case of M: looked at again until it is parked, then the takeover is finished */
    sim_take_hook = NULL;
    EXPECT(!a->alive, "the main task was not ended");
    EXPECT(!entry_info("A", &e) && g_unload_calls == 1, "the module was not freed exactly once after the main task was parked (%d free(s))", g_unload_calls);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    END;
}

CASE(lifecycle_stop_waits_for_a_main_task_that_has_not_parked_yet) {
    sim_run_main_tasks = true;
    g_entry = lc_m_entry;
    lc_m_may_fault = false;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_coroutines = true;
    sim_task_t *a = load_mod("A", 0);
    sim_coroutines = false;                             /* no turn for M while mod_stop sleeps: it stays between the notify and the suspend */
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    lc_m_task = a;

    g_usb_hook = lc_fault_m_in_the_usb_hook;            /* between the start of the stop and its wait */
    espm_err_t rc = espm_registry_unload("A");
    g_usb_hook = NULL;

    espm_registry_entry_t e;
    EXPECT(sim_deleted_unparked == 0,
           "mod_stop deleted the main task %d time(s) before it had finished parking itself: its vTaskSuspend(NULL) would run on a deleted task", sim_deleted_unparked);
    EXPECT(rc == ESPM_ERR_BUSY, "mod_stop answered %d (OK only if gone, BUSY while espm_reap has not finished)", (int)rc);
    EXPECT(g_unload_calls == 0 && entry_info("A", &e),
           "the module was freed (%d free(s)) under a main task that is on its way to the suspend of its trampoline", g_unload_calls);

    sim_take_hook = lc_finish_parking;
    run_reaper();                                       /* espm_reap holds the case of M: it ends the task and frees the module once M is parked */
    sim_take_hook = NULL;
    EXPECT(!a->alive, "the main task was not ended");
    EXPECT(!entry_info("A", &e) && g_unload_calls == 1, "the module was not freed exactly once after the main task was parked (%d free(s))", g_unload_calls);
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    END;
}

/* ---- The host removes a task of its own through ESPM ----
 *
 * components/comm/process.c recycles a stuck command worker through espm_registry_recycle_borrower(), but for a handler built into the firmware, and when
 * that call answers NOT_FOUND, it deleted the handle itself, outside both locks of ESPM's. A worker that stood inside a section of the registry's lock (a
 * built-in handler that calls espm_registry_list() in a loop) died holding it, and the next mod_list waited for ever: the same freeze as for a module task, from the host's side.
 * espm_registry_delete_host_task() is the delete of every task of a module, offered for a task that is not one. On a tree without it these cases do what
 * the firmware did (vTaskDelete of the handle), which is their red. */

extern espm_err_t espm_registry_delete_host_task(TaskHandle_t task) __attribute__((weak));

static espm_err_t lc_delete_host_task(TaskHandle_t task)
{
    if (espm_registry_delete_host_task) return espm_registry_delete_host_task(task);
    vTaskDelete(task);                                  /* what the firmware did: the handle, outside the locks */
    return ESPM_OK;
}

CASE(lifecycle_delete_host_task_does_not_leave_a_lock_with_a_dead_task) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *w = sim_new_task("espm_cmdw");          /* a worker running a handler built into the firmware: it belongs to no module ... */
    lc_loops_on_the_locks(w);                           /* ... and takes the registry's lock and the watchdog's in a tight loop */

    espm_err_t rc = lc_delete_host_task(w);

    EXPECT(rc == ESPM_OK, "the delete answered %d for a plain task of the host", (int)rc);
    EXPECT(!w->alive, "the task of the host was not deleted");
    EXPECT(sim_died_holding == 0, LC_DEAD_HOLDING_MSG("the host's delete"), sim_died_holding);
    lc_next_command();
    END;
}

CASE(lifecycle_delete_host_task_waits_for_a_victim_on_the_other_core) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *w = sim_new_task("espm_cmdw");
    lc_loops_on_the_locks(w);
    w->other_core = true;
    sim_ipi_ticks = 3;

    espm_err_t rc = lc_delete_host_task(w);

    EXPECT(rc == ESPM_OK, "the delete answered %d for a plain task of the host", (int)rc);
    EXPECT(!w->alive, "the task of the host was not deleted");
    EXPECT(sim_died_holding == 0, LC_WINDOW_MSG("the host's delete"), sim_died_holding);
    lc_next_command();
    END;
}

CASE(lifecycle_delete_host_task_refuses_what_the_registry_follows) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    EXPECT(espm_registry_delete_host_task != NULL, "espm_registry_delete_host_task does not exist: the firmware can only delete the handle of its own task");
    if (!espm_registry_delete_host_task) END;
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc_kid = wrap_task_create(lc_kid, "kid", 2048, NULL, 4);
    sim_cur = disp;
    sim_task_t *kid = sim_find("kid");
    EXPECT(rc_kid == 0 && kid, "precondition: the child was not created (rc=%d)", rc_kid);
    if (!kid) END;
    sim_task_t *w = sim_new_task("espm_cmdw"), *plain = sim_new_task("host");
    sim_cur = w;
    espm_registry_set_borrower("A");                    /* the worker is the borrower of A now */
    sim_cur = disp;

    EXPECT(espm_registry_delete_host_task(NULL) == ESPM_ERR_INVALID, "a NULL task is not refused as invalid");
    EXPECT(espm_registry_delete_host_task(sim_cur) == ESPM_ERR_INVALID, "the calling task can delete itself through this call");
    EXPECT(espm_registry_delete_host_task(a) == ESPM_ERR_INVALID && a->alive, "the main task of a module was deleted (or not refused as invalid)");
    EXPECT(espm_registry_delete_host_task(kid) == ESPM_ERR_INVALID && kid->alive, "a child of a module was deleted (or not refused as invalid)");
    EXPECT(espm_registry_delete_host_task(w) == ESPM_ERR_INVALID && w->alive,
           "the borrower of a module was deleted (or not refused as invalid): espm_registry_recycle_borrower removes that one and clears the borrow");
    EXPECT(sim_forced_deletes == 0, "a refused call deleted %d task(s)", sim_forced_deletes);
    EXPECT(espm_registry_delete_host_task(plain) == ESPM_OK && !plain->alive, "a plain task of the host was not deleted");
    EXPECT(sim_forced_deletes == 1 && sim_stale_delete == 0, "%d delete(s), %d of a task that no longer exists", sim_forced_deletes, sim_stale_delete);
    END;
}

CASE(lifecycle_stop_drops_the_commands_of_the_module_it_stops_once) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;
    g_lc_unreg_calls = 0;
    g_cmd_unreg_hook = lc_count_unreg_of_a;

    espm_err_t rc = espm_registry_unload("A");

    g_cmd_unreg_hook = NULL;
    espm_registry_entry_t e;
    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(g_lc_unreg_calls == 1, "the commands of A were dropped %d times by one stop, expected once", g_lc_unreg_calls);
    EXPECT(!entry_info("A", &e) && g_unload_calls == 1, "A was not freed exactly once (%d free(s))", g_unload_calls);
    END;
}

/* ---- An INIT that lasts longer than the loader's wait ----
 *
 * espm_registry_load() waits 5 s for the INIT of the module it made, then answers and goes on, and the loader's task ends: components/comm/loader.c
 * deletes load_task as soon as the call returns. An INIT can last longer through the documented API (wifi_scan 3 to 5 s, the BLE synchronisation wait,
 * modem_at up to 120 s, delay_ms), and the module's task then notified the handle it had copied when it started: the TCB of a task that is gone, freed
 * by the idle task and maybe the TCB of the next load_task. The handle now lives in a table under s_mutex; the loader takes it back in the hold that
 * follows its wait (and drops what was given to it in between); the module's task notifies a handle that is still there, looked at and used in one hold.
 * The first two cases are red on 3c3ae6c. The third is their control: it fails on a tree whose module never wakes the loader. */

static espm_err_t g_lc_loader_rc;
static unsigned   g_lc_pending_on_loader;

/* mod_load's task: one load of module S, and the notifications still given to the task when the call returns. */
static void lc_loader_one_load(void *arg)
{
    (void)arg;
    g_lc_loader_rc = load_cfg("S", 0, ESPM_CORE_ANY);
    g_lc_pending_on_loader = sim_cur->notif;            /* what the next wait of this task would find already given */
}

/* ... and the same as the firmware's load_task, which ends as soon as the call returns (components/comm/loader.c). */
static void lc_loader_load_task(void *arg)
{
    lc_loader_one_load(arg);
    vTaskDelete(NULL);
}

CASE(lifecycle_init_longer_than_the_loader_wait_notifies_nobody) {
    sim_run_main_tasks = false;                         /* the module's task has not run INIT when the loader's wait ends */
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *l = sim_new_task("mod_load");
    l->fn = lc_loader_load_task;
    sim_run(l);
    EXPECT(!l->alive, "precondition: the loader's task is still there after the load");
    espm_registry_entry_t e;
    EXPECT(g_lc_loader_rc == ESPM_OK && entry_info("S", &e) && e.task != NULL, "precondition: S is not loaded after the wait (load answered %d)", (int)g_lc_loader_rc);
    if (!entry_info("S", &e) || e.task == NULL) END;

    sim_run((sim_task_t *)e.task);                      /* INIT ends now, more than 5 s after the load began */

    EXPECT(sim_stale_notify == 0,
           "INIT ended after the loader's task had gone: xTaskNotifyGive on %d deleted task(s), the TCB of the loader, freed by the idle task and maybe the next load_task's",
           sim_stale_notify);
    END;
}

/* The module's INIT ends in the instant between the end of the loader's wait and the loader's next hold of the registry's lock. */
static void lc_finish_init_of_s(void)
{
    sim_take_hook = NULL;                               /* once */
    sim_task_t *s = sim_find("S");
    if (s) sim_run(s);
}

CASE(lifecycle_init_ending_as_the_loader_wait_ends_leaves_no_notification_on_the_loader) {
    sim_run_main_tasks = false;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *l = sim_new_task("mod_load");
    l->fn = lc_loader_one_load;                         /* the loader stays: a host whose loader serves other loads than this one */
    sim_take_hook = lc_finish_init_of_s;                /* the wait found nothing and the time moved: INIT ends here */
    sim_run(l);
    sim_take_hook = NULL;

    EXPECT(g_lc_loader_rc == ESPM_OK, "the load answered %d", (int)g_lc_loader_rc);
    EXPECT(g_lc_pending_on_loader == 0,
           "the loader came back from the load with %u notification(s) given to it after its wait: the next wait of that task, for another module, returns at once, before that module's INIT",
           g_lc_pending_on_loader);
    EXPECT(sim_stale_notify == 0, "%d notification(s) to a task that no longer exists", sim_stale_notify);
    END;
}

CASE(lifecycle_init_within_the_loader_wait_wakes_the_loader_and_leaves_nothing_pending) {
    sim_run_main_tasks = true;                          /* the module's task runs INIT as soon as it exists, as on a single core */
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *l = sim_new_task("mod_load");
    l->fn = lc_loader_one_load;
    const uint32_t t0 = sim_now;
    sim_run(l);

    EXPECT(g_lc_loader_rc == ESPM_OK, "the load answered %d", (int)g_lc_loader_rc);
    EXPECT((uint32_t)(sim_now - t0) < 5000, "the loader spent %u ms in the wait for an INIT that had ended: the module's task did not wake it", (unsigned)(sim_now - t0));
    EXPECT(g_lc_pending_on_loader == 0, "the loader came back with %u notification(s) pending", g_lc_pending_on_loader);
    EXPECT(sim_stale_notify == 0, "%d notification(s) to a task that no longer exists", sim_stale_notify);
    END;
}

/* A module killed during its INIT frees its slot while its loader still waits (the loader is only woken by an INIT that ends, so it waits the whole 5 s), and another
 * load takes the slot. When the first loader's wait is over it takes itself out of the table of loaders: its own cell only, or the second loader, which is still
 * waiting for ITS module, would never be woken. Two loaders at once need tasks that can be stopped inside their wait: coroutines, stopped by the hook of the wait. */
static espm_err_t g_lc_l1_rc, g_lc_l2_rc;

static void lc_load_a(void *arg) { (void)arg; g_lc_l1_rc = load_cfg("A", 0, ESPM_CORE_ANY); }
static void lc_load_b(void *arg) { (void)arg; g_lc_l2_rc = load_cfg("B", 0, ESPM_CORE_ANY); }
static void lc_loader_stops_in_its_wait(void) { sim_yield(); }

CASE(lifecycle_loader_that_waited_longest_does_not_take_out_the_loader_that_took_its_slot) {
    sim_run_main_tasks = false;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *l1 = sim_new_task("mod_load_a"), *l2 = sim_new_task("mod_load_b");
    l1->coro = l2->coro = true;
    l1->fn = lc_load_a;
    l2->fn = lc_load_b;

    sim_take_hook = lc_loader_stops_in_its_wait;
    sim_run(l1);                                        /* the first loader is inside its wait for A's INIT */
    sim_task_t *a = sim_find("A");
    EXPECT(a != NULL && l1->alive, "precondition: the first loader or A is not there");
    if (!a) END;
    a->fn = lc_main_of_a_faults;                        /* A is killed before its INIT ends: the panic path frees the slot */
    sim_run(a);
    run_reaper();
    espm_registry_entry_t e;
    EXPECT(!entry_info("A", &e), "precondition: A is still registered after its fault");

    sim_run(l2);                                        /* another load takes the slot, and waits for B's INIT too */
    sim_task_t *b = sim_find("B");
    EXPECT(b != NULL && l2->alive, "precondition: the second loader or B is not there");
    if (!b) END;

    sim_take_hook = NULL;
    sim_run(l1);                                        /* the first wait is over: A's loader reports and leaves */
    EXPECT(g_lc_l1_rc != ESPM_OK, "the load of A answered ESPM_OK for a module that was taken down during its INIT");
    sim_run(b);                                         /* B's INIT ends while its loader is still inside the wait */
    EXPECT(l2->notif == 1, "the loader of B was given %u notification(s) by the end of B's INIT, expected 1: the first loader took the second one out of the table", l2->notif);
    sim_run(l2);
    EXPECT(g_lc_l2_rc == ESPM_OK, "the load of B answered %d", (int)g_lc_l2_rc);
    END;
}

/* ---- The name the trampoline noted ----
 *
 * Xtensa: a main task that is not pinned can change core between the return from the exception and the read of the name, and read the case of the other
 * core (espm_panic.c, s_pending_kill[2]): "" when nothing ever faulted there, else the name of the last module that did. espm_reap trusted it.
 * The model cannot make a task migrate, so the cases give the trampoline the name a migrated one would have read (lc_trampoline takes it). espm_reap now
 * names the module by the HANDLE of the faulted task when the registry knows the task (a main task, a child, the task the firmware lent), and keeps the
 * name the trampoline noted for a task the registry does not know. The cases of the main task come from the review: the second and the third are red on
 * 3c3ae6c, the first is their control. The child, the lent task and the unknown task are guards of the same path (mutants: see the report). */

static void lc_x_main_faults_noted_empty(void *arg) { (void)arg; lc_trampoline(""); }   /* migrated: the other core's case was never written */
static void lc_x_main_faults_noted_as_y(void *arg)  { (void)arg; lc_trampoline("Y"); }  /* migrated: the other core's case still names Y */
static void lc_x_main_faults_noted_as_x(void *arg)  { (void)arg; lc_trampoline("X"); }  /* control: the right name */

/* X (and Y, when asked) are loaded as the firmware's mod_load does it: any core, a watchdog of 30000 ms. The main task of X faults and the trampoline notes the
 * name that `fn` gives it. After espm_reap: X is gone, Y did not fault and is as it was, and 31 s later the watchdog notifies no task that was deleted. */
static void lc_noted_name_case(void (*fn)(void *), const char *label, bool load_y)
{
    sim_reset();
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *y = load_y ? load_mod("Y", 30000) : NULL;
    sim_task_t *x = load_mod("X", 30000);
    EXPECT(x != NULL && (!load_y || y != NULL), "[%s] the modules did not load", label);
    if (!x || (load_y && !y)) return;

    x->fn = fn;
    sim_run(x);                                         /* the main task faults: parked, and noted for espm_reap */
    run_reaper();

    espm_registry_entry_t ex, ey;
    const bool x_there = entry_info("X", &ex), y_there = entry_info("Y", &ey);
    fprintf(stderr, "  INFO[%s]: X main alive=%d registered=%d; Y registered=%d alive=%d dying=%d\n",
            label, (int)x->alive, (int)x_there, (int)y_there, y ? (int)y->alive : -1, y_there ? (int)ey.dying : -1);
    EXPECT(!x->alive, "[%s] the main task that faulted was not deleted", label);
    EXPECT(!x_there, "[%s] module X, whose main task faulted, is still registered: the takeover was about another module, or about none", label);
    if (load_y) EXPECT(y_there && y->alive && !ey.dying, "[%s] module Y, which did not fault, was taken down", label);

    const int before = sim_stale_notify;
    sim_now += 31000;
    wd_cycle(1);
    EXPECT(sim_stale_notify == before,
           "[%s] the watchdog called xTaskNotifyGive on %d deleted task(s): the main task was deleted with its watchdog slot still active", label, sim_stale_notify - before);
}

CASE(lifecycle_fault_noted_under_the_right_name_takes_over_the_module_and_its_slot) { lc_noted_name_case(lc_x_main_faults_noted_as_x, "right name", true); END; }
CASE(lifecycle_fault_noted_under_an_empty_name_takes_over_the_module_that_faulted)  { lc_noted_name_case(lc_x_main_faults_noted_empty, "empty name", false); END; }
CASE(lifecycle_fault_noted_under_another_modules_name_spares_that_module)           { lc_noted_name_case(lc_x_main_faults_noted_as_y, "name of Y", true); END; }

static void lc_kid_of_x_faults_noted_as_y(void *arg) { (void)arg; lc_trampoline("Y"); }

CASE(lifecycle_fault_of_a_child_noted_under_another_modules_name_takes_over_its_owner) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *y = load_mod("Y", 0);
    sim_task_t *x = load_mod("X", 0);
    EXPECT(x != NULL && y != NULL, "the modules did not load");
    if (!x || !y) END;
    sim_task_t *disp = sim_cur;
    sim_cur = x;
    int rc_kid = wrap_task_create(lc_kid, "kid", 2048, NULL, 4);
    sim_cur = disp;
    sim_task_t *kid = sim_find("kid");
    EXPECT(rc_kid == 0 && kid, "precondition: the child was not created (rc=%d)", rc_kid);
    if (!kid) END;
    kid->fn = lc_kid_of_x_faults_noted_as_y;

    sim_run(kid);
    run_reaper();

    espm_registry_entry_t ex, ey;
    EXPECT(!kid->alive, "the child that faulted was not deleted");
    EXPECT(!entry_info("X", &ex) && !x->alive, "module X, which owns the child that faulted, was not taken over: the name the trampoline noted was believed");
    EXPECT(entry_info("Y", &ey) && y->alive && !ey.dying, "module Y, which did not fault, was taken down");
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    END;
}

static void lc_lent_worker_of_x_faults_noted_as_y(void *arg)
{
    (void)arg;
    espm_registry_set_borrower("X");                    /* the worker takes the borrow of X before it runs X's handler */
    lc_trampoline("Y");
}

CASE(lifecycle_fault_of_a_lent_task_noted_under_another_modules_name_takes_over_the_borrowed_module) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *y = load_mod("Y", 0);
    sim_task_t *x = load_mod("X", 0);
    EXPECT(x != NULL && y != NULL, "the modules did not load");
    if (!x || !y) END;
    EXPECT(espm_registry_enter("X"), "precondition: the dispatcher could not borrow X (a command was accepted)");
    sim_task_t *w = sim_new_task("espm_cmdw");
    w->fn = lc_lent_worker_of_x_faults_noted_as_y;

    sim_run(w);
    run_reaper();

    espm_registry_entry_t ex, ey;
    EXPECT(entry_info("X", &ex) && ex.dying, "module X, whose handler faulted on the task the firmware lent, was not taken over: the name the trampoline noted was believed");
    EXPECT(!x->alive, "the main task of X was not deleted by the takeover");
    EXPECT(w->alive && w->suspended, "espm_reap deleted the task the firmware lent, or left it running: the firmware keeps its handle");
    EXPECT(entry_info("Y", &ey) && y->alive && !ey.dying, "module Y, which did not fault, was taken down");
    END;
}

static void lc_stray_task_faults_in_x(void *arg) { (void)arg; lc_trampoline("X"); }

CASE(lifecycle_fault_on_a_task_the_registry_does_not_know_keeps_the_name_the_trampoline_noted) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *x = load_mod("X", 0);
    EXPECT(x != NULL, "module X did not load");
    if (!x) END;
    sim_task_t *stray = sim_new_task("esp_timer");      /* registered with nobody: a callback of the firmware that ran code of X */
    stray->fn = lc_stray_task_faults_in_x;

    sim_run(stray);
    run_reaper();

    espm_registry_entry_t e;
    EXPECT(!entry_info("X", &e) && !x->alive, "module X was not taken over: for a task the registry does not know, the name the trampoline noted is all there is");
    EXPECT(!stray->alive, "the task registered with nobody was not deleted");
    EXPECT(sim_stale_delete == 0, "%d delete(s) of a task that no longer exists", sim_stale_delete);
    END;
}
