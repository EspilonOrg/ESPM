/* SPDX-License-Identifier: MIT */
/*
 * Group "r2m4": the watchdog and a handle that went stale. When two modules
 * expire in the same cycle the watchdog used to take BOTH handles under its mutex
 * and use them one after the other, outside it: the second module's notify came
 * 200 ms plus the first teardown later. If the operator stopped that second module
 * in between, its task was gone and the notify landed on a freed TCB (or on an
 * unrelated task that was given the same one), then the kill callback was called
 * for a module that no longer existed.
 */

static sim_task_t *g_m4_b;
static int         g_m4_sb;
static bool        g_m4_done;

/* During A's grace window the operator stops B: mod_stop unregisters the watchdog
 * slot first, then B's task exits and its TCB is released. */
static void m4_operator_stops_b(TickType_t t)
{
    if (t != 200 || g_m4_done) return;
    g_m4_done = true;
    espm_watchdog_unregister(g_m4_sb);
    vTaskDelete(g_m4_b);
}

CASE(r2m4_stale_notify_two_expiries) {
    EXPECT(espm_watchdog_start(8, ESPM_CORE_ANY) == ESPM_OK, "watchdog start");
    espm_watchdog_set_kill_cb(rec_kill);
    sim_task_t *a = sim_new_task("A");
    g_m4_b = sim_new_task("B");
    int sa = espm_watchdog_register(a, "A", 100);
    g_m4_sb = espm_watchdog_register(g_m4_b, "B", 100);
    EXPECT(sa >= 0 && g_m4_sb >= 0 && sa != g_m4_sb, "registration: %d %d", sa, g_m4_sb);

    sim_now += 1000;                            /* both silent for a second */
    sim_delay_hook = m4_operator_stops_b;
    wd_cycle(2);

    EXPECT(sim_stale_notify == 0,
           "xTaskNotifyGive on a task that no longer exists (%d time(s))", sim_stale_notify);
    EXPECT(a->notif == 1, "A was not soft-killed exactly once (notif=%u)", (unsigned)a->notif);
    EXPECT(kills_of("A") == 1, "kill callback for A: %d call(s)", kills_of("A"));
    EXPECT(kills_of("B") == 0,
           "kill callback called for B, which the operator had already stopped (%d)", kills_of("B"));
    END;
}

/* Witness, passes before and after: nobody interferes, both modules are served
 * once, in slot order, each notified while its task is alive. */
CASE(r2m4_two_expiries_both_served) {
    EXPECT(espm_watchdog_start(8, ESPM_CORE_ANY) == ESPM_OK, "watchdog start");
    espm_watchdog_set_kill_cb(rec_kill);
    sim_task_t *a = sim_new_task("A"), *b = sim_new_task("B");
    espm_watchdog_register(a, "A", 100);
    espm_watchdog_register(b, "B", 100);
    sim_now += 1000;
    wd_cycle(2);

    EXPECT(sim_stale_notify == 0, "stale notify: %d", sim_stale_notify);
    EXPECT(a->notif == 1 && b->notif == 1, "notifications A=%u B=%u",
           (unsigned)a->notif, (unsigned)b->notif);
    EXPECT(g_kn == 2, "kill callback called %d time(s), expected 2", g_kn);
    EXPECT(g_kn == 2 && !strcmp(g_kname[0], "A") && !strcmp(g_kname[1], "B"),
           "kill order: %s then %s", g_kname[0], g_kname[1]);
    EXPECT(g_kn == 2 && g_ktask[0] == a && g_ktask[1] == b, "kill callback got the wrong handles");
    END;
}
