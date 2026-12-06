/* SPDX-License-Identifier: MIT */
/*
 * Group "ownres": task_exit() only deletes a task task_create made, and what a module holds through the
 * table (sockets, mutexes, queues, caps_malloc blocks) is given back when the module is unloaded or killed.
 */

/* The releases the registry asked for: kind and value, in order. */
static int      g_rel_n;
static int      g_rel_kind[16];
static intptr_t g_rel_val[16];

void espm_syscall_own_release(int kind, intptr_t value)
{
    if (g_rel_n < 16) { g_rel_kind[g_rel_n] = kind; g_rel_val[g_rel_n] = value; }
    g_rel_n++;
}

static bool released(int kind, intptr_t value)
{
    for (int i = 0; i < g_rel_n && i < 16; i++)
        if (g_rel_kind[i] == kind && g_rel_val[i] == value) return true;
    return false;
}

/* The main task of a module, or a command handler on the firmware's worker, is not the module's to delete. */
CASE(ownres_task_exit_from_the_main_task_returns_and_deletes_nothing) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    volatile bool returned = false;
    wrap_task_exit();                       /* the old code deleted the task here and never came back */
    returned = true;
    sim_cur = disp;

    EXPECT(returned, "task_exit did not return to its caller");
    EXPECT(a->alive, "the main task of the module was deleted");
    espm_registry_entry_t e;
    EXPECT(entry_info("A", &e) && e.task == (TaskHandle_t)a, "the registry entry lost its task handle");
    END;
}

static void own_take_all(void)
{
    EXPECT(espm_own_add(ESPM_OWN_SOCK, 5), "socket record refused");
    EXPECT(espm_own_add(ESPM_OWN_MUTEX, 0x1000), "mutex record refused");
    EXPECT(espm_own_add(ESPM_OWN_QUEUE, 0x2000), "queue record refused");
    EXPECT(espm_own_add(ESPM_OWN_MEM, 0x3000), "block record refused");
    espm_own_add(ESPM_OWN_SOCK, 6);
    espm_own_drop(ESPM_OWN_SOCK, 6);        /* released by the module itself: must not come back */
}

static void own_expect_all(const char *when)
{
    EXPECT(released(ESPM_OWN_SOCK, 5), "%s: the socket was not released", when);
    EXPECT(released(ESPM_OWN_MUTEX, 0x1000), "%s: the mutex was not released", when);
    EXPECT(released(ESPM_OWN_QUEUE, 0x2000), "%s: the queue was not released", when);
    EXPECT(released(ESPM_OWN_MEM, 0x3000), "%s: the block was not released", when);
    EXPECT(!released(ESPM_OWN_SOCK, 6), "%s: a socket the module closed itself was closed again", when);
}

/* A module killed while it holds one of each: the registry cannot block on the kill path, espm_reap gives them back. */
CASE(ownres_killed_module_resources_are_released_by_the_reaper) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    own_take_all();
    sim_cur = disp;

    espm_registry_on_module_killed("A", NULL);
    run_reaper();
    own_expect_all("after the kill");

    /* The slot loaded again does not inherit anything. */
    int before = g_rel_n;
    sim_task_t *b = load_mod("B", 0);
    EXPECT(b != NULL, "module B did not load");
    run_reaper();
    EXPECT(g_rel_n == before, "a module loaded in the slot released %d record(s) that were not its own", g_rel_n - before);
    END;
}

/* A module stopped cleanly gives back what it still holds, at the unload. */
CASE(ownres_unloaded_module_resources_are_released) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    own_take_all();
    sim_cur = disp;

    (void)espm_registry_unload("A");
    own_expect_all("after the unload");
    END;
}

/* The table is bounded: a full table refuses the record, never overruns. */
CASE(ownres_table_is_bounded) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    if (!a) END;
    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int refused = 0;
    for (int i = 1; i <= 200; i++)
        if (!espm_own_add(ESPM_OWN_MEM, 0x10000 + i)) refused++;
    sim_cur = disp;
    EXPECT(refused == 200 - 128, "expected 72 records refused past the bound, got %d", refused);
    END;
}
