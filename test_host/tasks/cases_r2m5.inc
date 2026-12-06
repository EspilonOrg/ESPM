/* SPDX-License-Identifier: MIT */
/*
 * Group "r2m5": a watchdog slot released twice. When a module's watchdog
 * expires, the watchdog marks the slot free at once; a later mod_stop of that same
 * module (its teardown was deferred, the entry is still there) unregistered the
 * index it still remembered, which another module had been given in the meantime:
 * that module silently lost its watchdog.
 *
 * Two layers, because there are two stale copies of the index: the watchdog's own
 * table (a slot handed out again before the registry knows about the expiry) and
 * the registry entry (wd_handle kept after the slot went back).
 */

static sim_task_t *g_m5_b;
static int         g_m5_sb = -2;
static bool        g_m5_done;

/* B loads while A's expiry is being processed (inside A's 200 ms grace window). */
static void m5_b_loads_in_window(TickType_t t)
{
    if (t != 200 || g_m5_done) return;
    g_m5_done = true;
    g_m5_sb = espm_watchdog_register(g_m5_b, "B", 100);
}

CASE(r2m5_slot_not_reissued_before_ack) {
    EXPECT(espm_watchdog_start(8, ESPM_CORE_ANY) == ESPM_OK, "watchdog start");
    espm_watchdog_set_kill_cb(rec_kill);
    sim_task_t *a = sim_new_task("A"), *c = sim_new_task("C");
    g_m5_b = sim_new_task("B");
    int sa = espm_watchdog_register(a, "A", 100);

    sim_now += 500;
    sim_delay_hook = m5_b_loads_in_window;
    wd_cycle(1);                                /* A expires; B loads during the grace window */
    sim_delay_hook = NULL;
    EXPECT(g_m5_sb >= 0 && g_m5_sb != sa,
           "slot %d handed to B before A's expiry was acknowledged (B got %d)", sa, g_m5_sb);

    espm_watchdog_unregister(sa);               /* a late mod_stop of A, with its old index */
    sim_now += 500;
    g_kn = 0;
    wd_cycle(1);                                /* B stays silent */
    EXPECT(kills_of("B") == 1, "B is not watched any more after unregister(%d): %d expiry", sa, kills_of("B"));

    int sc = espm_watchdog_register(c, "C", 100);
    EXPECT(sc == sa, "slot %d never came back (C got %d)", sa, sc);
    END;
}

static void kid_forever(void *arg) { (void)arg; for (;;) { } }   /* never run: only counted */

CASE(r2m5_unload_after_expiry) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 1000);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    /* A has a child still inside when its watchdog expires: the teardown is deferred
     * and the entry stays, with whatever wd_handle it had. */
    sim_task_t *disp = sim_cur;
    sim_cur = a;
    EXPECT(wrap_task_create(kid_forever, "kid", 2048, NULL, 5) == 0, "task_create");
    sim_cur = disp;

    sim_now += 2000;                            /* A never feeds */
    wd_cycle(1);
    espm_registry_entry_t e;
    EXPECT(entry_info("A", &e) && e.dying, "A's teardown was not deferred as the test needs");

    sim_task_t *b = load_mod("B", 1000);        /* takes the slot A had */
    EXPECT(b != NULL, "module B did not load");

    espm_registry_unload("A");                  /* the operator, after the fact */

    sim_now += 2000;                            /* B never feeds either */
    wd_cycle(1);
    EXPECT(!entry_info("B", &e),
           "B survived two silent seconds: the stop of A released B's watchdog slot");
    END;
}
