/* SPDX-License-Identifier: MIT */
/*
 * Group "nvsns": the NVS namespace of nvs_set / nvs_get / nvs_del is the name of the module that owns the calling task.
 *
 * The namespace used to be the NAME OF THE CALLING TASK. Every command handler runs on one task the firmware owns (espm_cmdw
 * in the Espilon firmware), so two modules that wrote the same key from their handlers shared one value, and a module's init,
 * which runs on the module's own task, did not see what its handlers had written. A task made with task_create() chose its
 * own namespace with the name it passed, and could pick one the firmware itself uses. The namespace is now the registration
 * name of the module that owns the calling task, resolved the way task_create resolves it; a caller that belongs to no module
 * gets -1 and nothing is opened.
 *
 * The wrappers are the ones of the tree under test (run.sh cuts them out of src/espm_syscall.c) over the real registry and the
 * model of NVS in sim.c. The borrow of the worker (taken by enter only when nobody holds it, kept until leave) is covered by the
 * "children" group and is not repeated: these cases only need a worker that has set_borrower for the module it runs.
 */

static int nvs_put(const char *k, const char *v) { return wrap_nvs_set(k, v, strlen(v) + 1); }

static int nvs_read(const char *k, char *out, size_t cap)
{
    size_t n = cap;
    return wrap_nvs_get(k, out, &n);
}

/* The firmware accepts a command of module `name` (enter, on the dispatcher), and its worker starts the handler (set_borrower). */
static sim_task_t *nvs_handler_starts(const char *name)
{
    sim_task_t *disp = sim_find("dispatcher"), *w = sim_find("espm_cmdw");
    if (!w) w = sim_new_task("espm_cmdw");
    sim_cur = disp;
    espm_registry_enter(name);
    sim_cur = w;
    espm_registry_set_borrower(name);
    return w;                                           /* sim_cur is the worker, inside the handler */
}

/* A module's own task writes under the module's name, whatever the name has in length (15 is the most the registry keeps). */
CASE(nvsns_main_task_keeps_the_module_name) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    sim_task_t *l = load_mod("abcdefghijklmno", 0);                 /* 15 characters */
    EXPECT(a != NULL && l != NULL, "modules A and abcdefghijklmno did not both load");
    if (!a || !l) END;

    sim_task_t *disp = sim_cur;
    sim_cur = a;
    EXPECT(nvs_put("k", "from A") == 0, "nvs_set from the main task of A failed");
    EXPECT(sim_nvs_value("A", "k", NULL, 0) == 7,
           "the value of A is not in the namespace 'A' (the namespace the call opened: '%s')", sim_nvs_last_ns);
    sim_cur = l;
    EXPECT(nvs_put("k", "from long") == 0, "nvs_set from the main task of a 15-character module failed");
    EXPECT(sim_nvs_value("abcdefghijklmno", "k", NULL, 0) == 10,
           "the value is not in the namespace of the whole 15-character name (the namespace the call opened: '%s')",
           sim_nvs_last_ns);
    sim_cur = disp;
    END;
}

/* A handler runs on the worker the firmware owns, not on the module's task: its values are still the module's, and the
 * module's own task finds them. */
CASE(nvsns_handler_uses_the_module_not_the_worker) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_task_t *w = nvs_handler_starts("A");
    EXPECT(nvs_put("k", "from handler") == 0, "nvs_set from the handler of A failed");
    EXPECT(strcmp(sim_nvs_last_ns, "A") == 0,
           "the handler of A opened the namespace '%s', not 'A'", sim_nvs_last_ns);
    EXPECT(sim_nvs_value("espm_cmdw", "k", NULL, 0) < 0, "the value was stored in the namespace of the worker task");
    espm_registry_leave("A");                                       /* on the worker: the handler returns */

    sim_cur = a;
    char buf[16] = "";
    EXPECT(nvs_read("k", buf, sizeof(buf)) == 0 && !strcmp(buf, "from handler"),
           "the main task of A does not find what its handler stored: got '%s'", buf);
    (void)w;
    sim_cur = disp;
    END;
}

/* Two modules whose handlers run on the same worker use the same key and keep two values. */
CASE(nvsns_two_modules_same_key_stay_apart) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    sim_task_t *b = load_mod("B", 0);
    EXPECT(a != NULL && b != NULL, "modules A and B did not both load");
    if (!a || !b) END;

    sim_task_t *disp = sim_cur;
    nvs_handler_starts("A");
    EXPECT(nvs_put("k", "from A") == 0, "nvs_set from the handler of A failed");
    espm_registry_leave("A");
    nvs_handler_starts("B");
    EXPECT(nvs_put("k", "from B") == 0, "nvs_set from the handler of B failed");
    espm_registry_leave("B");

    char va[16] = "", vb[16] = "";
    nvs_handler_starts("A");
    int ra = nvs_read("k", va, sizeof(va));
    espm_registry_leave("A");
    nvs_handler_starts("B");
    int rb = nvs_read("k", vb, sizeof(vb));
    espm_registry_leave("B");
    sim_cur = disp;

    EXPECT(ra == 0 && !strcmp(va, "from A"), "A reads '%s' (rc=%d) from its own key: another module's value, or none", va, ra);
    EXPECT(rb == 0 && !strcmp(vb, "from B"), "B reads '%s' (rc=%d) from its own key", vb, rb);
    END;
}

/* A task made with task_create, and the task that one makes, belong to the module: they read what the module stored and
 * what they store is the module's, whatever name they were given. */
static int  g_nvs_kid_rc = 99, g_nvs_deep_rc = 99;
static char g_nvs_kid_val[16], g_nvs_deep_val[16];

static void nvs_deep(void *arg)
{
    (void)arg;
    size_t n = sizeof(g_nvs_deep_val);
    g_nvs_deep_rc = wrap_nvs_get("k", g_nvs_deep_val, &n);
    nvs_put("deep", "g");
    wrap_task_exit();                                               /* never returns */
}

static void nvs_kid(void *arg)
{
    (void)arg;
    size_t n = sizeof(g_nvs_kid_val);
    g_nvs_kid_rc = wrap_nvs_get("k", g_nvs_kid_val, &n);
    nvs_put("kid", "c");
    wrap_task_create(nvs_deep, "deep", 2048, NULL, 5);
    wrap_task_exit();                                               /* never returns */
}

CASE(nvsns_child_shares_its_module_space) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_task_t *disp = sim_cur;
    sim_task_t *w = nvs_handler_starts("A");
    EXPECT(nvs_put("k", "from A") == 0, "nvs_set from the handler of A failed");
    EXPECT(wrap_task_create(nvs_kid, "poller", 2048, NULL, 5) == 0, "task_create from the handler was refused");
    sim_cur = disp;

    sim_task_t *kid = sim_find("poller");
    EXPECT(kid != NULL, "the child was not created");
    if (kid) sim_run(kid);                                          /* the child runs, and creates a child of its own */
    sim_task_t *deep = sim_find("deep");
    EXPECT(deep != NULL, "the child of the child was not created");
    if (deep) sim_run(deep);

    EXPECT(g_nvs_kid_rc == 0 && !strcmp(g_nvs_kid_val, "from A"),
           "the child reads rc=%d '%s' from the key its module stored", g_nvs_kid_rc, g_nvs_kid_val);
    EXPECT(g_nvs_deep_rc == 0 && !strcmp(g_nvs_deep_val, "from A"),
           "the child of the child reads rc=%d '%s' from the key its module stored", g_nvs_deep_rc, g_nvs_deep_val);
    EXPECT(sim_nvs_value("A", "kid", NULL, 0) == 2 && sim_nvs_value("A", "deep", NULL, 0) == 2,
           "what the children stored is not in the namespace of their module");
    EXPECT(sim_nvs_value("poller", "kid", NULL, 0) < 0 && sim_nvs_value("deep", "deep", NULL, 0) < 0,
           "a child stored into a namespace named after itself");
    (void)w;
    END;
}

/* A task that belongs to no module (a service task of the firmware, a callback it runs) gets -1 from the three calls, and
 * no namespace is opened for it. */
CASE(nvsns_task_of_no_module_is_refused) {
    sim_run_main_tasks = true;
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    sim_task_t *a = load_mod("A", 0);
    EXPECT(a != NULL, "module A did not load");
    if (!a) END;

    sim_cur = sim_new_task("Tmr Svc");                              /* not a module's task, not a child, never a borrower */

    /* The namespace named after this task holds a value, so that a call which still goes by the name of the task finds it:
     * each of the three calls must refuse on its own, not only the one that creates a namespace. */
    nvs_handle_t seed;
    EXPECT(nvs_open("Tmr Svc", NVS_READWRITE, &seed) == ESP_OK && nvs_set_blob(seed, "k", "v", 2) == ESP_OK,
           "the model of NVS refused to seed the namespace of the task");
    nvs_close(seed);
    sim_nvs_opens = 0;

    char buf[16];
    size_t n = sizeof(buf);
    int rs = wrap_nvs_set("k", "v", 2), rg = wrap_nvs_get("k", buf, &n), rd = wrap_nvs_del("k");
    EXPECT(rs == -1, "nvs_set from a task that belongs to no module returned %d", rs);
    EXPECT(rg == -1, "nvs_get from a task that belongs to no module returned %d", rg);
    EXPECT(rd == -1, "nvs_del from a task that belongs to no module returned %d", rd);
    EXPECT(sim_nvs_opens == 0,
           "nvs_open was called %d time(s) for a caller that belongs to no module (last namespace: '%s')",
           sim_nvs_opens, sim_nvs_last_ns);
    END;
}
