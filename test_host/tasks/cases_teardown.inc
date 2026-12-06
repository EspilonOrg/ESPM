/* SPDX-License-Identifier: MIT */
/*
 * Group "teardown": who frees a module when two contexts reach the end of its teardown.
 *
 * _finish_teardown() gives the module's text back to the loader and only then clears the entry. Until it has, the entry looks like
 * one with nobody inside to every other context that looks at it. Two pairs of contexts used to get there for the same module:
 *
 *   - the last context inside the module (a command handler that returns) and the wait of mod_stop, which polls the entry every
 *     20 ms: case teardown_last_leaver_and_stop_free_once;
 *   - the watchdog or panic path, which has taken the module over, and a mod_stop that arrives while that path finishes: case
 *     teardown_kill_path_and_stop_free_once.
 *
 * Both come from the final review of ESPM 1.0: the first was reproduced, the second is the
 * sequence deduced from the code and not reproduced. Each case counts the loader's free (g_unload_calls in main.c): one module,
 * one free. The registry now decides who frees a module with a transition under its lock that only the first context to reach it
 * crosses, so the loser leaves the entry alone.
 *
 * What the model cannot say is said in sim.h: it proves the ORDER of operations, not what two cores do with them.
 */

/* ── The last context out against mod_stop's wait ─────────────────────────── */

static jmp_buf     g_td_jb;
static sim_task_t *g_td_worker;

/* The worker, preempted inside the loader's free: it does not come back, and the entry stays as _finish_teardown left it. */
static void td_preempted_in_the_free(void)
{
    longjmp(g_td_jb, 1);
}

/* The first 20 ms step of mod_stop's wait: the handler on the worker returns, so the worker is the last context out. */
static void td_handler_returns(TickType_t t)
{
    if (t != 20 || !g_td_worker) return;
    sim_task_t *w = g_td_worker, *back = sim_cur;
    g_td_worker = NULL;
    sim_cur = w;
    g_unload_hook = td_preempted_in_the_free;
    if (setjmp(g_td_jb) == 0) espm_registry_leave("A");
    sim_cur = back;                                     /* mod_stop's tick: its poll of the entry resumes */
}

CASE(teardown_last_leaver_and_stop_free_once) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    EXPECT(load_mod("A", 1000) != NULL, "module A did not load");

    /* The worker is inside a handler of A when the operator stops A. */
    sim_task_t *w = sim_new_task("espm_cmdw"), *back = sim_cur;
    sim_cur = w;
    EXPECT(espm_registry_enter("A"), "the worker could not enter A");
    sim_cur = back;

    g_td_worker = w;
    sim_delay_hook = td_handler_returns;
    espm_err_t rc = espm_registry_unload("A");
    sim_delay_hook = NULL;

    EXPECT(g_td_worker == NULL, "precondition: the worker's leave did not run inside the wait");
    /* The free is held in the loader by the case: the module is still listed, so the answer is BUSY (under way), never an early OK. */
    EXPECT(rc == ESPM_ERR_BUSY, "mod_stop returned %d", (int)rc);
    EXPECT(g_unload_calls == 1,
           "the loader was asked to free the module %d times: the last leaver and mod_stop both tore it down", g_unload_calls);
    END;
}

/* ── The kill path against a mod_stop that arrives while it finishes ──────── */

static bool g_td_stop_armed;
static int  g_td_stop_rc = -1;

/* The kill path asks the host to drop the module's commands after it took the module over and before it frees it. The operator's
 * mod_stop arrives at that moment (on the other core, in the firmware). */
static void td_stop_arrives(const char *name)
{
    if (!g_td_stop_armed || strcmp(name, "A")) return;
    g_td_stop_armed = false;
    sim_task_t *back = sim_cur;
    int         lim  = sim_delay_limit, cnt = sim_delay_count;
    sim_delay_limit = 0;
    sim_cur = sim_find("dispatcher");
    g_td_stop_rc = (int)espm_registry_unload("A");
    sim_cur = back;
    sim_delay_limit = lim;
    sim_delay_count = cnt;
}

CASE(teardown_kill_path_and_stop_free_once) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    sim_now += 2000;                                    /* silent for two seconds: its watchdog is due */

    g_td_stop_armed = true;
    g_cmd_unreg_hook = td_stop_arrives;
    wd_cycle(1);                                        /* expiry, grace window, kill path */
    g_cmd_unreg_hook = NULL;

    espm_registry_entry_t e;
    EXPECT(!g_td_stop_armed, "precondition: the kill path never asked the host to drop the commands of A");
    EXPECT(g_td_stop_rc == (int)ESPM_ERR_BUSY, "the concurrent mod_stop returned %d (OK only when gone, BUSY while the other context frees it)", g_td_stop_rc);
    EXPECT(!entry_info("A", &e), "A is still registered after the kill path finished");
    EXPECT(a && !a->alive, "the task of A was not deleted");
    EXPECT(g_unload_calls == 1,
           "the loader was asked to free the module %d times: the kill path and mod_stop both tore it down", g_unload_calls);
    END;
}

/* ── A context entering a module while mod_stop frees it ──────────────────── */

/* mod_stop takes the module when nobody is inside (no borrower), and that is the one claim of the teardown that did not mark the
 * module dying. espm_registry_enter looks at `dying` and at nothing else, so the dispatcher - which had looked the command of A up
 * before mod_stop dropped them - could enter A between the claim and the end of the free.
 *
 * The model has one thread: the context that arrives is the hook of the loader's free (g_unload_hook in main.c), which runs once, on
 * the first entry of espm_unload, with the module still in its slot and its text about to go. That is the latest moment at which a
 * context can still be told it may go in. */
static bool g_td_entered;

static void td_command_arrives(void)
{
    sim_task_t *w = sim_find("espm_cmdw"), *back = sim_cur;
    sim_cur = w;
    g_td_entered = espm_registry_enter("A");
    if (g_td_entered) espm_registry_leave("A");         /* the handler returns at once: the books stay straight for the checks below */
    sim_cur = back;
}

CASE(teardown_stop_refuses_a_context_during_the_free) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    EXPECT(load_mod("A", 1000) != NULL, "module A did not load");
    sim_new_task("espm_cmdw");

    g_unload_hook = td_command_arrives;
    espm_err_t rc = espm_registry_unload("A");

    espm_registry_entry_t e;
    EXPECT(g_unload_calls == 1, "precondition: the loader was asked to free the module %d times, expected 1", g_unload_calls);
    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(!g_td_entered,
           "a context entered A while mod_stop was freeing its text: the claim was taken and the module was not marked dying");
    EXPECT(!entry_info("A", &e), "A is still registered after mod_stop");
    END;
}

/* ── The slot changes hands while mod_stop waits ──────────────────────────── */

/* mod_stop's wait sleeps 20 ms at a time without the lock and looks at the SLOT each time it wakes. If the last context out frees the
 * module and a mod_load puts another one in the slot meanwhile, the slot is not empty and has nobody inside: the wait took it for
 * the module it had been waiting on and freed the NEW one. The load runs on a task of its own in the firmware (load_task in
 * components/comm/loader.c), not on the task that runs mod_stop, so nothing keeps the two apart. */
static sim_task_t *g_td_b;

static void td_slot_changes_hands(TickType_t t)
{
    if (t != 20 || !g_td_worker) return;
    sim_task_t *w = g_td_worker, *back = sim_cur;
    g_td_worker = NULL;
    sim_cur = w;
    espm_registry_leave("A");                           /* the last context out: A is freed and its slot is empty */
    sim_cur = back;
    g_td_b = load_mod("B", 1000);                       /* mod_load of another module: the first free slot is the one A had */
}

CASE(teardown_wait_leaves_a_reloaded_slot_alone) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    EXPECT(load_mod("A", 1000) != NULL, "module A did not load");

    sim_task_t *w = sim_new_task("espm_cmdw"), *back = sim_cur;
    sim_cur = w;
    EXPECT(espm_registry_enter("A"), "the worker could not enter A");
    sim_cur = back;

    g_td_worker = w;
    sim_delay_hook = td_slot_changes_hands;
    espm_err_t rc = espm_registry_unload("A");
    sim_delay_hook = NULL;

    espm_registry_entry_t e;
    EXPECT(g_td_worker == NULL, "precondition: the worker's leave did not run inside the wait");
    EXPECT(g_td_b != NULL, "precondition: B did not load into the slot A had freed");
    EXPECT(rc == ESPM_OK, "mod_stop returned %d", (int)rc);
    EXPECT(entry_info("B", &e), "B is not registered: the stop of A freed the module that took A's slot");
    EXPECT(g_unload_calls == 1,
           "the loader was asked to free %d modules, expected 1 (A, by its last context): the stop of A freed B too", g_unload_calls);
    EXPECT(!entry_info("B", &e) || !e.dying, "B was marked dying by the stop of A");
    END;
}

/* ── The free of a module is not done on the stack of a child ─────────────── */

static sim_task_t *g_tc_child;

/* mod_stop's first 20 ms step: the only child leaves through the firmware's own exit, and is the last one out. */
static void tc_child_leaves(TickType_t t)
{
    if (t != 20 || !g_tc_child) return;
    sim_task_t *c = g_tc_child, *back = sim_cur;
    g_tc_child = NULL;
    sim_cur = c;
    wrap_task_exit();
    sim_cur = back;
}

/* A child's stack is the size its module asked for (2048 bytes in mod_childtask); on the S3 the free of the module text from that stack ended in an
 * abort (reset 0xc). The last child to leave hands the free to espm_reap, which has the stack for it: the loader is asked once, and not from the child. */
CASE(teardown_last_child_does_not_free_the_module_on_its_own_stack) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc = wrap_task_create(kid_exits, "kidtd", 2048, NULL, 2);
    sim_cur = disp;
    g_tc_child = sim_find("kidtd");
    EXPECT(rc == 0 && g_tc_child, "precondition: the child was not created (rc=%d)", rc);
    if (!g_tc_child) END;

    g_unload_ctx[0] = '\0';
    sim_delay_hook = tc_child_leaves;
    (void)espm_registry_unload("A");
    sim_delay_hook = NULL;
    run_reaper();

    EXPECT(g_tc_child == NULL, "precondition: the child did not leave inside the wait");
    EXPECT(g_unload_calls == 1, "the loader was asked to free the module %d times, expected once", g_unload_calls);
    EXPECT(strcmp(g_unload_ctx, "kidtd") != 0, "the module was freed on the child's own stack (task '%s')", g_unload_ctx);
    EXPECT(!strcmp(g_unload_ctx, "espm_reap"), "the module was freed by '%s', expected espm_reap", g_unload_ctx);
    END;
}

/* ── a handler that outlasts the wait: OK only when the module is gone, and the last context out frees it ─────────────────────
 *
 * A command handler of the module (mod_sendhog's flood, 10 s) is still running when the wait of mod_stop is over. The stop used to answer OK at once
 * and mark the module ORPHANED with dying cleared: the handler returned, nobody freed the module, and it stayed listed for good (HOG: still in mod_list 10 s
 * after the stop). Now the answer is BUSY (it is still listed), the module stays dying, and the handler's leave frees it. */
CASE(teardown_stop_answers_busy_while_a_handler_runs_and_the_leave_frees_the_module) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    EXPECT(load_mod("A", 1000) != NULL, "module A did not load");

    sim_task_t *w = sim_new_task("espm_cmdw"), *back = sim_cur;
    sim_cur = w;
    EXPECT(espm_registry_enter("A"), "the worker could not enter A");
    sim_cur = back;

    espm_err_t rc = espm_registry_unload("A");              /* the handler does not leave within the wait */
    espm_registry_entry_t e;
    EXPECT(rc == ESPM_ERR_BUSY, "mod_stop answered %d while the module is still listed with a handler inside, expected BUSY (not an early OK)", (int)rc);
    EXPECT(entry_info("A", &e) && e.dying, "the module is not dying after the stop gave up waiting: the leave of the handler would not free it");

    sim_cur = w;
    espm_registry_leave("A");                               /* the handler returns */
    sim_cur = back;
    EXPECT(!entry_info("A", &e), "A is still listed after the last context left: nothing freed it");
    EXPECT(g_unload_calls == 1, "the loader was asked to free the module %d times, expected once", g_unload_calls);
    END;
}
