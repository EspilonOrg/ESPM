/* SPDX-License-Identifier: MIT */
/*
 * Group "children": task_create() refuses a child the registry cannot follow.
 *
 * The teardown waits for, and stops, only the children the registry has recorded. A task that was
 * created anyway and left unrecorded keeps running after the module's text is freed, its next
 * instruction fetch lands in freed memory, and that fault belongs to no module: the whole board
 * reboots. So task_create() creates a task only when it can record it, and returns -1 otherwise:
 * the child table is full, the module is being stopped, or the caller belongs to no loaded module.
 * A command worker inside a module's handler belongs to that module until the handler leaves, also when the
 * dispatcher accepts another command of the same module meanwhile (the last three cases).
 *
 * Nothing in these cases runs a child unless it says so (sim_run): a child is created and counted,
 * as it is on a board between its creation and its first scheduling.
 */

static void kid_exits(void *arg)
{
    (void)arg;
    wrap_task_exit();           /* never returns */
}

static bool kid_alive(const char *name)
{
    sim_task_t *t = sim_find(name);
    return t && t->alive;
}

static int kids_alive(const char *prefix, int n)
{
    int c = 0;
    for (int i = 0; i < n; i++) {
        char nm[16];
        snprintf(nm, sizeof(nm), "%s%d", prefix, i);
        if (kid_alive(nm)) c++;
    }
    return c;
}

/* A priority above the ceiling is lowered to it, not refused. The firmware keeps its control tasks above the ceiling, so a module task that
 * loops or floods the link cannot starve the channel that stops it; mod_redteam asks for 5 and 6 and must run at 4 instead of failing to start. */
CASE(children_priority_above_the_ceiling_is_capped_not_refused) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int rc6 = wrap_task_create(kid_exits, "p6", 2048, NULL, 6);
    int rc2 = wrap_task_create(kid_exits, "p2", 2048, NULL, 2);
    int rc4 = wrap_task_create(kid_exits, "p4", 2048, NULL, 4);
    int rc9 = wrap_task_create(kid_exits, "p9", 2048, NULL, 9);
    int rcn = wrap_task_create(kid_exits, "pneg", 2048, NULL, -1);
    sim_cur = disp;

    sim_task_t *p6 = sim_find("p6"), *p2 = sim_find("p2"), *p4 = sim_find("p4"), *p9 = sim_find("p9");
    EXPECT(rc6 == 0 && p6, "a request at 6 was refused (rc=%d): it must be lowered to the ceiling", rc6);
    EXPECT(p6 && p6->prio == 4, "a request at 6 runs at %d, expected 4", p6 ? (int)p6->prio : -1);
    EXPECT(rc2 == 0 && p2 && p2->prio == 2, "a request at 2 must stay at 2 (rc=%d, runs at %d)", rc2, p2 ? (int)p2->prio : -1);
    EXPECT(rc4 == 0 && p4 && p4->prio == 4, "a request at the ceiling must stay there (rc=%d, runs at %d)", rc4, p4 ? (int)p4->prio : -1);
    EXPECT(rc9 == 0 && p9 && p9->prio == 4, "a request at 9, above the watchdog's 8, must be lowered too (rc=%d, runs at %d)", rc9, p9 ? (int)p9->prio : -1);
    EXPECT(rcn != 0 && sim_find("pneg") == NULL, "a negative priority is nonsense and must still be refused (rc=%d)", rcn);
    END;
}

/* The main task of a module is held to the same ceiling as the tasks it makes: the priority of the load configuration is lowered to it, not refused, and the default is
 * the ceiling itself. A main task at 5 ran above the control tasks of the firmware, and a loop in it starved the channel that stops it. The ceiling is written out so that this
 * file also builds against a tree from before it, to fail there. */
#ifndef CONFIG_ESPM_MODULE_TASK_PRIO_MAX
#define CONFIG_ESPM_MODULE_TASK_PRIO_MAX 4
#endif

/* Loads a module that asks for `requested` (-1: the default of ESPM_LOAD_CONFIG_DEFAULT) and answers the priority its main task runs at, or -1. */
static int main_prio_of(const char *name, int requested)
{
    espm_load_config_t c = ESPM_LOAD_CONFIG_DEFAULT();
    c.name = name; c.data = g_blob; c.data_size = sizeof(g_blob);
    c.verify = false; c.timeout_ms = 0; c.core_id = ESPM_CORE_ANY;
    if (requested >= 0) c.priority = requested;
    if (espm_registry_load(&c) != ESPM_OK) return -1;
    espm_registry_entry_t e;
    return (entry_info(name, &e) && e.task) ? (int)((sim_task_t *)e.task)->prio : -1;
}

CASE(children_main_task_priority_is_lowered_to_the_ceiling_not_refused) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    const int cap = CONFIG_ESPM_MODULE_TASK_PRIO_MAX;
    const int p6 = main_prio_of("m6", 6), p9 = main_prio_of("m9", 9), p2 = main_prio_of("m2", 2), pc = main_prio_of("mc", cap);
    const int pd = main_prio_of("md", -1), p0 = main_prio_of("m0", 0);
    EXPECT(p6 == cap, "a module loaded at priority 6 runs its main task at %d, expected the ceiling (%d)", p6, cap);
    EXPECT(p9 == cap, "a module loaded at priority 9, above the watchdog's 8, runs its main task at %d, expected the ceiling (%d)", p9, cap);
    EXPECT(p2 == 2, "a module loaded at priority 2 runs its main task at %d, expected 2: below the ceiling nothing changes", p2);
    EXPECT(pc == cap, "a module loaded at the ceiling runs its main task at %d, expected %d", pc, cap);
    EXPECT(pd == cap, "ESPM_LOAD_CONFIG_DEFAULT() gives a main task at %d, expected the ceiling (%d): the default is the ceiling", pd, cap);
    EXPECT(p0 == cap, "a priority of 0 (not set) gives a main task at %d, expected the default, the ceiling (%d)", p0, cap);
    END;
}

/* 16 children are accepted, the 17th is refused and NOT created, a place freed by task_exit() is
 * given again, and a teardown leaves no child behind. */
CASE(children_table_full_refuses_the_17th) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int accepted = 0, refused = 0;
    for (int i = 0; i < 17; i++) {
        char nm[16];
        snprintf(nm, sizeof(nm), "kid%d", i);
        if (wrap_task_create(kid_exits, nm, 2048, NULL, 5) == 0) accepted++; else refused++;
    }
    sim_cur = disp;

    EXPECT(accepted == 16 && refused == 1,
           "16 children are accepted and the 17th refused: accepted=%d refused=%d", accepted, refused);
    EXPECT(sim_find("kid16") == NULL, "the 17th child was created although the registry cannot follow it");
    EXPECT(entry_in_use("A") == 16, "in_use=%d, expected the 16 recorded children", entry_in_use("A"));

    /* One child leaves: its place is free again. The refusal above must not have used one up. */
    sim_task_t *first = sim_find("kid0");
    EXPECT(first != NULL, "kid0 missing");
    if (first) sim_run(first);
    EXPECT(entry_in_use("A") == 15, "kid0 exited but in_use=%d", entry_in_use("A"));
    sim_cur = a;
    int rc = wrap_task_create(kid_exits, "again", 2048, NULL, 5);
    sim_cur = disp;
    EXPECT(rc == 0, "task_create refused with a free place: rc=%d", rc);
    EXPECT(entry_in_use("A") == 16, "in_use=%d after the place was taken again", entry_in_use("A"));

    /* The operator stops A: every task it created must be gone, or it would run in freed text. */
    espm_registry_unload("A");
    int left = kids_alive("kid", 17) + (kid_alive("again") ? 1 : 0);
    EXPECT(left == 0, "%d child task(s) outlived the unload of their module and run in freed text", left);
    END;
}

/* The limit is shared by every loaded module (the table is one table): B cannot start a task while
 * A holds all 16 places. This pins what the public documentation of task_create says. */
CASE(children_limit_is_shared_by_all_modules) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    sim_task_t *b = load_mod("B", 0);
    EXPECT(a != NULL && b != NULL, "modules A and B did not both load");
    if (!a || !b) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    int accepted = 0;
    for (int i = 0; i < 16; i++) {
        char nm[16];
        snprintf(nm, sizeof(nm), "a%d", i);
        if (wrap_task_create(kid_exits, nm, 2048, NULL, 5) == 0) accepted++;
    }
    sim_cur = b;
    int rc = wrap_task_create(kid_exits, "b0", 2048, NULL, 5);
    sim_cur = disp;

    EXPECT(accepted == 16, "A should hold 16 children: %d", accepted);
    EXPECT(rc == -1, "B got a task while the 16 places are taken: rc=%d", rc);
    EXPECT(!kid_alive("b0"), "a task of B exists although no place was free for it");
    EXPECT(entry_in_use("B") == 0, "B counts %d child(ren)", entry_in_use("B"));
    END;
}

/* mod_stop A while one of A's children, still inside A's code, asks for another task. */
static int g_late_tried;
static int g_late_rc = 99;

static void late_child_asks(TickType_t ticks)
{
    (void)ticks;
    espm_registry_entry_t e;
    if (g_late_tried || !entry_info("A", &e) || !e.dying) return;
    g_late_tried = 1;
    sim_task_t *saved = sim_cur;
    sim_cur = sim_find("worker");
    g_late_rc = wrap_task_create(kid_exits, "late", 2048, NULL, 5);
    sim_cur = saved;
}

CASE(children_refused_while_the_module_is_stopping) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    EXPECT(wrap_task_create(kid_exits, "worker", 2048, NULL, 5) == 0, "the first child was refused");
    sim_cur = disp;

    /* The stop waits for "worker" to leave, and marks A dying while it waits. */
    sim_delay_hook = late_child_asks;
    espm_registry_unload("A");
    sim_delay_hook = NULL;

    EXPECT(g_late_tried, "A was never dying while the stop waited: this case proves nothing");
    EXPECT(g_late_rc == -1, "task_create gave %d to a module that is being stopped", g_late_rc);
    EXPECT(!kid_alive("late"),
           "a task was created for a module that is being stopped: the teardown does not know it, "
           "and it runs in freed text");
    END;
}

/* A caller that belongs to no loaded module (the dispatcher outside any command, a task of the
 * firmware) gets nothing: there is no module whose teardown could stop the task. */
CASE(children_refused_for_a_caller_without_a_module) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    int rc = wrap_task_create(kid_exits, "stray", 2048, NULL, 5);   /* sim_cur is the dispatcher */
    EXPECT(rc == -1, "task_create gave %d to a caller that belongs to no module", rc);
    EXPECT(!kid_alive("stray"), "a task was created for a caller that belongs to no module");
    EXPECT(entry_in_use("A") == 0, "A counts %d child(ren) it never asked for", entry_in_use("A"));
    END;
}

/* The firmware (components/comm/process.c) takes the borrow on the dispatcher when it accepts a command, before
 * queueing it (enter), and re-points the borrower at the worker when the worker starts the handler (set_borrower).
 * The dispatcher can accept the next command of the same module while the worker is still inside the handler of
 * the first one. That handler still belongs to the module: its task_create is accepted and the child is recorded. */
static void idle_task(void *arg) { (void)arg; }

/* Fills *disp and *w; returns false when the module did not load. A stands for the module. */
static bool worker_setup(sim_task_t **disp, sim_task_t **w)
{
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) return false;
    *disp = sim_cur;
    TaskHandle_t wh = NULL;
    xTaskCreate(idle_task, "cmdw", 2048, NULL, 1, &wh);
    *w = sim_find("cmdw");
    EXPECT(*w != NULL && *w != *disp, "no worker task distinct from the dispatcher");
    return *w != NULL && *w != *disp;
}

CASE(children_worker_stays_the_owner_when_a_second_command_is_accepted) {
    sim_task_t *disp, *w;
    if (!worker_setup(&disp, &w)) END;

    EXPECT(espm_registry_enter("A"), "dispatcher: the first command was not accepted");
    sim_cur = w;
    espm_registry_set_borrower("A");                                    /* the worker starts the first command */
    int first = wrap_task_create(kid_exits, "j1a", 2048, NULL, 5);
    sim_cur = disp;
    EXPECT(espm_registry_enter("A"), "dispatcher: the second command was not accepted");
    sim_cur = w;
    int second = wrap_task_create(kid_exits, "j1b", 2048, NULL, 5);     /* still inside the first handler */
    sim_cur = disp;

    EXPECT(first == 0, "the first spawn of the handler was refused: rc=%d", first);
    EXPECT(second == 0, "the handler, still running on the worker, was refused by task_create once the dispatcher "
                        "accepted a second command of its module: rc=%d", second);
    EXPECT(kid_alive("j1a") && kid_alive("j1b"), "a child of the handler was not created");
    EXPECT(entry_in_use("A") == 4, "in_use=%d, expected 2 accepted commands + 2 recorded children", entry_in_use("A"));
    END;
}

/* The borrow ends with the handler, and a command accepted meanwhile does not give it to the dispatcher: after
 * leave() neither the worker (between two commands) nor the dispatcher belongs to the module, and the worker owns
 * the module again the moment it starts the next command. */
CASE(children_borrow_ends_with_the_handler) {
    sim_task_t *disp, *w;
    if (!worker_setup(&disp, &w)) END;

    EXPECT(espm_registry_enter("A"), "dispatcher: the first command was not accepted");
    sim_cur = w;
    espm_registry_set_borrower("A");
    sim_cur = disp;
    EXPECT(espm_registry_enter("A"), "dispatcher: the second command was not accepted");
    sim_cur = w;
    espm_registry_leave("A");                                           /* the first handler returns */
    int idle_w = wrap_task_create(kid_exits, "idlew", 2048, NULL, 5);
    sim_cur = disp;
    int idle_d = wrap_task_create(kid_exits, "idled", 2048, NULL, 5);
    EXPECT(idle_w == -1, "the worker, between two commands, got a task: rc=%d", idle_w);
    EXPECT(idle_d == -1, "the dispatcher got a task for a module whose handler left: rc=%d", idle_d);
    EXPECT(!kid_alive("idlew") && !kid_alive("idled"), "a task was created for a caller that runs no handler");

    sim_cur = w;
    espm_registry_set_borrower("A");                                    /* the worker starts the second command */
    int next = wrap_task_create(kid_exits, "j2", 2048, NULL, 5);
    sim_cur = disp;
    EXPECT(next == 0, "the second command's handler was refused: rc=%d", next);
    END;
}

/* enter() alone, with no hand-over, as documented: the task that took the borrow is the module's own for as long as it
 * holds it (a caller that runs the handler on the task that took the borrow never calls set_borrower), and leave() ends it. */
CASE(children_enter_makes_the_caller_the_owner_until_leave) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    EXPECT(espm_registry_enter("A"), "enter was refused");                        /* sim_cur is the dispatcher */
    int held = wrap_task_create(kid_exits, "held", 2048, NULL, 5);
    espm_registry_leave("A");
    int after = wrap_task_create(kid_exits, "after", 2048, NULL, 5);
    EXPECT(held == 0, "the task that took the borrow was refused while it held it: rc=%d", held);
    EXPECT(after == -1, "the task that left the module was given a task: rc=%d", after);
    EXPECT(!kid_alive("after"), "a task was created for a caller that left the module");
    END;
}
