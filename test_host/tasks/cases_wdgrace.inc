/* SPDX-License-Identifier: MIT */
/*
 * Group "wdgrace": the watchdog's grace window, and a module that is stopped, or
 * stopped and loaded again under the same name, inside it.
 *
 * When a module's watchdog expires the watchdog notifies its task, waits 200 ms for
 * it to leave by itself, then calls the registry back. The registry used to find the
 * entry by NAME alone. An operator who ran mod_stop and mod_load of the same name
 * inside that window had made the name point at a different module: the callback
 * force-deleted the task of the NEW instance, cleared its entry, detached its USB
 * device, and left the new instance's watchdog slot holding the handle of a task that
 * no longer existed, so the notification sent at that slot's own expiry landed on a
 * freed TCB.
 *
 * The callback now carries the slot that expired, and the registry acts on it only if
 * the entry still holds that slot. Each case runs with the real watchdog task and the
 * real registry; the operator acts from the watchdog's own 200 ms sleep.
 */

/* The firmware's USB glue, as far as the registry sees it: a call is counted when it is
 * for "A". The registry declares the hook weak; main.c defines it and calls g_usb_hook, which this
 * group installs below (a case of another group may replace it for its own run). */
static int   g_wg_detach_a;
static int   g_wg_detach_new;               /* detach calls that acted while a NEW A, loaded by the restart injected in them, held the name */
static void (*g_wg_in_detach)(void);        /* run once, inside the next detach call for "A", before that detach acts */
static sim_task_t *g_wg_a2;                 /* the instance the operator loaded */

static void wg_usb_detach(const char *name)
{
    if (strcmp(name, "A")) return;
    void (*f)(void) = g_wg_in_detach;
    g_wg_in_detach = NULL;
    if (f) {
        f();                                /* what the dispatcher gets in before this detach acts */
        espm_registry_entry_t e;
        if (g_wg_a2 && g_wg_a2->alive && entry_info("A", &e) && !e.dying) g_wg_detach_new++;
    }
    g_wg_detach_a++;
}

__attribute__((constructor)) static void wg_install_usb_hook(void) { g_usb_hook = wg_usb_detach; }

/* "mod_stop A" then "mod_load A", as the dispatcher would run them. Their own delays
 * belong to the dispatcher, not to the budget of the watchdog cycle that is running. */
static void wg_operator_stops_a(void)
{
    sim_task_t *back = sim_cur;
    int         lim  = sim_delay_limit, cnt = sim_delay_count;
    sim_delay_limit = 0;
    sim_cur = sim_find("dispatcher");
    espm_registry_unload("A");
    sim_cur = back;
    sim_delay_limit = lim;
    sim_delay_count = cnt;
}

static void wg_operator_restarts_a(void)
{
    sim_task_t *back = sim_cur;
    int         lim  = sim_delay_limit, cnt = sim_delay_count;
    wg_operator_stops_a();
    sim_delay_limit = 0;
    sim_cur = sim_find("dispatcher");
    g_wg_a2 = load_mod("A", 1000);
    sim_cur = back;
    sim_delay_limit = lim;
    sim_delay_count = cnt;
}

/* The grace window is the one 200 ms sleep of the watchdog task. */
static bool g_wg_acted;
static void wg_stop_in_grace(TickType_t t)
{
    if (t != 200 || g_wg_acted) return;
    g_wg_acted = true;
    wg_operator_stops_a();
}

static void wg_restart_in_grace(TickType_t t)
{
    if (t != 200 || g_wg_acted) return;
    g_wg_acted = true;
    wg_operator_restarts_a();
}

/* Load A, and let it stay silent for two seconds: its watchdog is due. */
static sim_task_t *wg_a_goes_silent(void)
{
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    sim_now += 2000;
    return a;
}

/* mod_stop and mod_load of the same name inside the grace window: the expiry that
 * reaches the registry afterwards belongs to the instance that is gone. */
CASE(wdgrace_reloaded_module_survives_stale_expiry) {
    if (!wg_a_goes_silent()) END;

    sim_delay_hook = wg_restart_in_grace;
    wd_cycle(1);                                /* expiry, grace window, callback */
    sim_delay_hook = NULL;

    espm_registry_entry_t e;
    bool there = entry_info("A", &e);
    EXPECT(g_wg_a2 != NULL, "the operator's reload of A did not happen");
    EXPECT(there, "the new A is gone: the expiry of the old one cleared its entry");
    EXPECT(g_wg_a2 && g_wg_a2->alive, "the task of the new A was deleted by the expiry of the old one");
    EXPECT(!there || !e.dying, "the new A was marked dying by the expiry of the old one");
    EXPECT(g_wg_detach_a == 1,
           "USB detach for 'A' ran %d time(s), expected 1 (the operator's stop, not the stale expiry)",
           g_wg_detach_a);

    /* The new A is a module like any other: silent for two seconds, it is notified while
     * its task exists and is taken down by its OWN expiry, which must not be mistaken for
     * a stale one. */
    sim_now += 2000;
    wd_cycle(1);
    EXPECT(sim_stale_notify == 0,
           "the watchdog notified a task that no longer exists (%d time(s))", sim_stale_notify);
    EXPECT(!entry_info("A", &e), "the new A, silent for two seconds, was not taken down by its own expiry");
    EXPECT(g_wg_a2 && !g_wg_a2->alive, "the task of the new A outlived its own expiry");
    END;
}

/* The same race, one step later: the restart lands while the callback is at its USB detach,
 * after the registry has decided that this expiry is the module's own and before the detach
 * acts. The detach acts on the NAME, so it has to find the expired module
 * still holding it: the stop finds that module taken - the callback is freeing it - and the
 * load finds the name in use. When the check was made in front of the detach, and nothing
 * kept the module for the callback, the restart completed and the detach cut the USB device
 * of the NEW A. */
CASE(wdgrace_restart_inside_the_callback) {
    sim_task_t *a = wg_a_goes_silent();
    if (!a) END;

    g_wg_in_detach = wg_operator_restarts_a;    /* fires from the callback's USB detach, before it acts */
    wd_cycle(1);

    espm_registry_entry_t e;
    EXPECT(g_wg_detach_new == 0,
           "the stale expiry ran the USB detach for 'A' while a NEW A held the name (%d time(s))", g_wg_detach_new);
    EXPECT(!entry_info("A", &e), "A is still registered after the callback that expired it");
    EXPECT(!a->alive, "the task of the expired A was not deleted");
    EXPECT(g_unload_calls == 1, "the loader was asked to free the module %d times, expected 1", g_unload_calls);

    /* Nothing is left of the expired module and the name is free again: the reload goes through, and the new A
     * is a module like any other. */
    g_wg_a2 = load_mod("A", 1000);
    EXPECT(g_wg_a2 != NULL && g_wg_a2->alive && entry_info("A", &e) && !e.dying,
           "the reload after the callback did not give a live A");
    EXPECT(sim_stale_notify == 0 && sim_stale_delete == 0,
           "a notification or a delete reached a task that is gone (%d, %d)", sim_stale_notify, sim_stale_delete);
    END;
}

/* The same race when a handler of A is still inside. The module is then not freed by the callback but by
 * the last context out, and that context can leave while the callback is at its USB detach, which acts on the NAME: the last
 * leaver frees A, the operator loads A again, and the detach cuts the USB device of the NEW A. The callback drops the module's
 * commands by name too, a step later, with the same exposure.
 *
 * The kill path counts itself among the contexts inside until it has done what it does by name, so the one that leaves last is
 * whoever finishes last, and the name stays in use until then. The competitor here is "the handler returns, then mod_load of the same
 * name", run from the callback's USB detach (before it acts) and from the drop of the commands. It is NOT a mod_stop: a stop would
 * wait for the callback, and the model cannot run the callback while a stop sleeps inside it. */
static sim_task_t *g_wg_worker;
static int         g_wg_load_rc = -2;       /* what the competitor's mod_load of "A" gave: 0 = it went through, -1 = refused, -2 = it never ran */
static int         g_wg_cmd_new;            /* drops of the commands of "A" that acted while a NEW A held the name */

static void wg_handler_returns_then_reload(void)
{
    sim_task_t *back = sim_cur;
    int         lim  = sim_delay_limit, cnt = sim_delay_count;
    sim_cur = g_wg_worker;
    espm_registry_leave("A");                   /* the handler returns: the last context out, if nothing else keeps A */
    sim_delay_limit = 0;
    sim_cur = sim_find("dispatcher");
    g_wg_a2 = load_mod("A", 1000);              /* mod_load of the same name, as the load task of the firmware runs it */
    g_wg_load_rc = g_wg_a2 ? 0 : -1;
    sim_cur = back;
    sim_delay_limit = lim;
    sim_delay_count = cnt;
}

static void wg_cmd_drop_sees_new_a(const char *name)
{
    espm_registry_entry_t e;
    if (strcmp(name, "A")) return;
    if (g_wg_a2 && g_wg_a2->alive && entry_info("A", &e) && !e.dying) g_wg_cmd_new++;
}

CASE(wdgrace_kill_with_a_handler_inside_keeps_the_name) {
    sim_task_t *a = wg_a_goes_silent();
    if (!a) END;
    g_wg_worker = sim_new_task("espm_cmdw");
    sim_task_t *back = sim_cur;
    sim_cur = g_wg_worker;
    EXPECT(espm_registry_enter("A"), "the worker could not enter A");
    sim_cur = back;

    g_wg_in_detach = wg_handler_returns_then_reload;    /* fires from the callback's USB detach, before it acts */
    g_cmd_unreg_hook = wg_cmd_drop_sees_new_a;
    wd_cycle(1);
    g_cmd_unreg_hook = NULL;

    espm_registry_entry_t e;
    EXPECT(g_wg_detach_new == 0,
           "the USB detach for 'A' ran while a NEW A held the name (%d time(s)): the last context out freed A first", g_wg_detach_new);
    EXPECT(g_wg_cmd_new == 0,
           "the commands of 'A' were dropped while a NEW A held the name (%d time(s))", g_wg_cmd_new);
    EXPECT(g_wg_load_rc != -2, "precondition: the competitor (the handler returns, then mod_load) never ran");
    EXPECT(g_wg_load_rc != 0, "the competitor's mod_load of 'A' went through while the kill path still held the name");
    EXPECT(g_wg_detach_a == 1, "USB detach for 'A' ran %d time(s), expected 1", g_wg_detach_a);
    EXPECT(!entry_info("A", &e), "A is still registered after the callback and its last context are done");
    EXPECT(!a->alive, "the task of the expired A was not deleted");
    EXPECT(g_unload_calls == 1, "the loader was asked to free the module %d times, expected 1", g_unload_calls);

    /* Nothing is left of the expired module and the name is free again: a reload gives a live A like any other. */
    g_wg_a2 = load_mod("A", 1000);
    EXPECT(g_wg_a2 != NULL && g_wg_a2->alive && entry_info("A", &e) && !e.dying,
           "the reload after the callback did not give a live A");
    EXPECT(sim_stale_notify == 0 && sim_stale_delete == 0,
           "a notification or a delete reached a task that is gone (%d, %d)", sim_stale_notify, sim_stale_delete);
    END;
}

/* Witness, passes before and after: A is stopped inside the window and not loaded again.
 * The expiry reaches the registry with nothing to act on. */
CASE(wdgrace_stop_without_reload) {
    sim_task_t *a = wg_a_goes_silent();
    if (!a) END;

    sim_delay_hook = wg_stop_in_grace;
    wd_cycle(1);
    sim_delay_hook = NULL;

    espm_registry_entry_t e;
    EXPECT(!entry_info("A", &e), "A is still registered after the operator stopped it");
    EXPECT(!a->alive, "the task of A is still alive after the operator stopped it");
    EXPECT(sim_stale_notify == 0 && sim_stale_delete == 0,
           "a notification or a delete reached a task that is gone (%d, %d)",
           sim_stale_notify, sim_stale_delete);
    END;
}

/* Witness, passes before and after: nobody interferes. A hung module is still taken
 * down by its expiry, once, and the identity check does not turn the real thing away. */
CASE(wdgrace_hung_module_still_killed) {
    sim_task_t *a = wg_a_goes_silent();
    if (!a) END;

    wd_cycle(1);

    espm_registry_entry_t e;
    EXPECT(!entry_info("A", &e), "the expired module is still registered");
    EXPECT(!a->alive, "the task of the expired module was not deleted");
    EXPECT(a->notif == 1, "the soft-kill notification reached A %u time(s), expected 1", (unsigned)a->notif);
    EXPECT(g_wg_detach_a == 1, "USB detach for 'A' ran %d time(s), expected 1", g_wg_detach_a);
    EXPECT(sim_stale_notify == 0 && sim_stale_delete == 0,
           "a notification or a delete reached a task that is gone (%d, %d)",
           sim_stale_notify, sim_stale_delete);
    END;
}
