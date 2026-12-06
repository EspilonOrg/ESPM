/* SPDX-License-Identifier: MIT */
/*
 * Group "r2h2": task_create. A child of higher priority than its creator
 * runs to task_exit() before the creator has recorded it. child_exit then finds
 * nothing to release, and the creator records a task that no longer exists: it
 * counts as a live child for ever, and mod_stop vTaskDelete()s a stale handle
 * (a freed TCB, or an unrelated task that was given the same one).
 *
 * The child is run "before task_create returns" (sim_preempt_children), which is
 * what a priority-6 child does to a priority-5 creator on a single-core chip, or
 * what the other core does on a dual-core one.
 */

static int g_kid_ran;

static void kid_short(void *arg)
{
    (void)arg;
    g_kid_ran++;
    wrap_task_exit();           /* never returns */
}

CASE(r2h2_child_exits_before_born) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;                                /* task_create is called from A's own task */
    sim_preempt_children = true;
    int rc = wrap_task_create(kid_short, "kid", 2048, NULL, 6);
    sim_cur = disp;

    EXPECT(rc == 0, "task_create refused: rc=%d", rc);
    EXPECT(g_kid_ran == 1, "the child did not run to completion first (ran %d)", g_kid_ran);
    EXPECT(entry_in_use("A") == 0,
           "a child that already exited still counts as live: in_use=%d", entry_in_use("A"));

    /* The operator stops A. A stale record makes the teardown wait 500 ms and then
     * delete a task that no longer exists. */
    espm_registry_unload("A");
    EXPECT(sim_stale_delete == 0,
           "mod_stop vTaskDelete()d a task that no longer exists (%d time(s))", sim_stale_delete);
    END;
}

/* Witness, passes before and after: a child that does NOT run first is counted
 * while it lives and released when it exits. */
CASE(r2h2_child_runs_after_create) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc = wrap_task_create(kid_short, "kid", 2048, NULL, 5);
    sim_cur = disp;
    EXPECT(rc == 0, "task_create refused: rc=%d", rc);
    EXPECT(g_kid_ran == 0, "the child ran before the scheduler gave it the CPU");
    EXPECT(entry_in_use("A") == 1, "a live child must be counted: in_use=%d", entry_in_use("A"));

    sim_task_t *kid = sim_find("kid");
    EXPECT(kid && kid->alive, "child task missing");
    if (kid) sim_run(kid);
    EXPECT(g_kid_ran == 1, "the child did not run");
    EXPECT(entry_in_use("A") == 0, "child exited but in_use=%d", entry_in_use("A"));
    END;
}
