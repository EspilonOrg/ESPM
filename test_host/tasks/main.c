/* SPDX-License-Identifier: MIT */
/*
 * Host regression tests for the ESPM task, watchdog and registry paths.
 *
 * Compiles the REAL src/espm_registry.c and src/espm_watchdog.c (separate
 * objects, nothing copied) against the one-thread FreeRTOS model of sim.c, and
 * cuts wrap_task_create / wrap_task_exit VERBATIM out of src/espm_syscall.c
 * (run.sh does the cut, the same way test_host/run.sh cuts its *-CORE blocks).
 * One case per finding; each must fail on the code that had the defect and pass
 * on the fix. Build and run with ./run.sh. Defects: a child of higher priority than its creator, a watchdog handle that went stale, a watchdog slot released twice, a core id the chip does not have;
 * the "children" group covers what task_create() refuses (table full, module
 * being stopped, caller without a module), the "load" group what
 * espm_registry_load() reports when the verifier refuses a blob, the "wdgrace"
 * group what the registry does with a watchdog expiry that reaches it after the
 * module was stopped, or stopped and loaded again, during the grace window, the
 * "teardown" group who frees a module when two contexts reach the end of its
 * teardown at once, the "lifecycle" group what a task is holding when the registry
 * deletes it, whether a module that polls should_exit() gets to leave by itself, and
 * what mod_stop does to a module that mod_load has not finished with, and the "region" group what a task inside an NVS call, which holds
 * a lock nobody can give back, is spared by the killers.
 *
 * What the model cannot say is said in sim.h. In short: it proves the ORDER of
 * operations the registry and the watchdog perform, not what a Xtensa or RISC-V
 * core does with them.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <setjmp.h>
#include <sys/wait.h>
#include <unistd.h>

#include "sim.h"
#include "espm_types.h"
#include "espm_module.h"
#include "espm_loader.h"
#include "espm_registry.h"
#include "espm_watchdog.h"
#if __has_include("espm_children.h")
#include "espm_children.h"
#endif
#if __has_include("espm_registry_priv.h")
#include "espm_registry_priv.h"
#endif

#include "esp_log.h"

/* The wrappers under test, as they are in the tree being tested. */
#include TASK_WRAPPERS_INC

/* ── What the registry calls into and this binary does not link ───────────── */

static int fake_entry(espm_sys_t *sys, int cmd, void *arg)
{
    (void)sys; (void)cmd; (void)arg;
    return 0;
}

espm_err_t espm_validate(const void *d, size_t n) { (void)d; (void)n; return ESPM_OK; }

/* What a case can steer in the stand-in of the ELF load: the entry point the module gets (fake_entry unless a case supplies its own,
 * for a module whose EXEC loops or whose STOP is counted), a hook that runs once inside the load (a context that arrives while the
 * loader is between its reservation of the slot and its first write into it), and the answer. */
static int (*g_entry)(espm_sys_t *, int, void *);
static void (*g_load_hook)(void);
static espm_err_t g_load_rc = ESPM_OK;

espm_err_t espm_load(const void *d, size_t n, espm_resolver_fn r, espm_module_t *m)
{
    (void)d; (void)n; (void)r;
    if (g_load_hook) { void (*h)(void) = g_load_hook; g_load_hook = NULL; h(); }
    memset(m, 0, sizeof(*m));
    m->entry = (void *)(g_entry ? g_entry : fake_entry);
    return g_load_rc;
}

/* The loader's free of a module's text. Counted, because freeing one module twice is the defect the "teardown" group looks for.
 * The model has one thread, so "another context runs while this one is inside the free" is a hook: it runs once, on the first
 * entry, before the module is cleared, and may leave by longjmp (a context preempted inside the free does not come back). */
static int  g_unload_calls;
static char g_unload_ctx[16];                       /* name of the task the free ran on (last call) */
static void (*g_unload_hook)(void);
void       espm_unload(espm_module_t *m)
{
    g_unload_calls++;
    snprintf(g_unload_ctx, sizeof(g_unload_ctx), "%s", sim_cur ? sim_cur->name : "?");
    if (g_unload_hook) { void (*h)(void) = g_unload_hook; g_unload_hook = NULL; h(); }
    memset(m, 0, sizeof(*m));
}

/* The USB glue's detach hook. The registry calls it, by name, on every path that takes a module down, after it decided that the
 * module is its to take and before it deletes the task: the one place a case can run "the module's task finishes leaving by itself"
 * between the look at the task and the delete. Nothing happens unless a case sets the hook. */
static void (*g_usb_hook)(const char *name);
void       espm_usb_detach_on_teardown(const char *name) { if (g_usb_hook) g_usb_hook(name); }

/* The host's command registry. There is nothing to unregister here, but a case can run another context at the moment the
 * registry asks for it: the kill path calls it after it has taken the module over and before it frees it. */
static void (*g_cmd_unreg_hook)(const char *name);
void       espilon_cmd_unregister_by_module(const char *name) { if (g_cmd_unreg_hook) g_cmd_unreg_hook(name); }

/* The stand-in for the verifier accepts everything unless a case says what it answers. */
static espm_err_t g_verify_rc = ESPM_OK;
espm_err_t espm_verify_blob(const void *b, size_t n, const void **e, size_t *en)
{
    if (g_verify_rc != ESPM_OK) return g_verify_rc;
    *e = b; *en = n;
    return ESPM_OK;
}
espm_err_t espm_syscall_init(espm_sys_t *s) { (void)s; return ESPM_OK; }
void       espm_panic_init(void) {}
int        espm_bus_driver_delete(int type, int index) { (void)type; (void)index; return 0; }
void       espm_ble_force_shutdown(void) {}

/* ── Runner ───────────────────────────────────────────────────────────────── */

static int g_fails;

#define EXPECT(cond, ...)                                                      \
    do { if (!(cond)) { g_fails++; fprintf(stderr, "  EXPECT: " __VA_ARGS__);  \
                        fputc('\n', stderr); } } while (0)
#define END return g_fails != 0

typedef int (*case_fn)(void);
static struct { const char *name; case_fn fn; } g_cases[128];
static int g_ncases;

#define CASE(n)                                                                \
    static int c_##n(void);                                                    \
    __attribute__((constructor)) static void reg_##n(void)                     \
    { if (g_ncases >= (int)(sizeof(g_cases) / sizeof(g_cases[0]))) { fputs("main.c: more cases than g_cases holds, raise it\n", stderr); abort(); } \
      g_cases[g_ncases].name = #n; g_cases[g_ncases].fn = c_##n; g_ncases++; } \
    static int c_##n(void)

/* ── Helpers shared by the case files ─────────────────────────────────────── */

static uint8_t g_blob[64];

static bool entry_info(const char *name, espm_registry_entry_t *out)
{
    espm_registry_entry_t all[ESPM_REGISTRY_MAX];
    int n = espm_registry_list(all, ESPM_REGISTRY_MAX);
    for (int i = 0; i < n; i++) {
        if (!strncmp(all[i].name, name, ESPM_NAME_MAX)) { *out = all[i]; return true; }
    }
    return false;
}

static int entry_in_use(const char *name)
{
    espm_registry_entry_t e;
    return entry_info(name, &e) ? (int)e.in_use : -1;
}

static espm_err_t load_cfg(const char *name, uint32_t timeout_ms, int core)
{
    espm_load_config_t c = ESPM_LOAD_CONFIG_DEFAULT();
    c.name = name; c.data = g_blob; c.data_size = sizeof(g_blob);
    c.verify = false; c.timeout_ms = timeout_ms; c.core_id = core;
    return espm_registry_load(&c);
}

/* Load a module and return its main task. */
static sim_task_t *load_mod(const char *name, uint32_t timeout_ms)
{
    espm_registry_entry_t e;
    if (load_cfg(name, timeout_ms, ESPM_CORE_ANY) != ESPM_OK) return NULL;
    return entry_info(name, &e) ? (sim_task_t *)e.task : NULL;
}

/* Run espm_reap, the task that ends what an exception trampoline parked: the model runs it when the case says so, which is what lets a
 * case look at the world between the trampoline and the cleanup. A tree from before it has no such task, and the call does nothing there. */
static void run_reaper(void)
{
    sim_task_t *r = sim_find("espm_reap");
    if (r) sim_run(r);
}

/* Run the watchdog task for one period plus `dead` grace windows, then leave it. */
static void wd_cycle(int dead)
{
    sim_task_t *wd = sim_find("espm_wd"), *prev = sim_cur;
    sim_cur = wd;
    sim_delay_count = 0;
    sim_delay_limit = 1 + dead;
    if (setjmp(sim_escape) == 0) wd->fn(NULL);
    sim_delay_limit = 0;
    sim_cur = prev;
}

/* Records what the watchdog tells the registry. */
static int          g_kn;
static char         g_kname[8][16];
static TaskHandle_t g_ktask[8];

static void rec_kill_2(const char *name, TaskHandle_t t)
{
    if (g_kn < 8) { snprintf(g_kname[g_kn], sizeof(g_kname[0]), "%s", name); g_ktask[g_kn] = t; }
    g_kn++;
}

static void rec_kill_3(const char *name, TaskHandle_t t, int handle)
{
    (void)handle;
    rec_kill_2(name, t);
}

/* The kill callback has a third argument (the slot that expired). This file is also built
 * against the tree from before that, to watch the "wdgrace" cases fail there (see run.sh),
 * so the recorder is chosen by the type of the callback the tree under test declares. */
#define rec_kill _Generic((espm_watchdog_kill_cb_t)0,                                  \
                          void (*)(const char *, TaskHandle_t): rec_kill_2,            \
                          default: rec_kill_3)

static int kills_of(const char *name)
{
    int c = 0;
    for (int i = 0; i < g_kn && i < 8; i++) if (!strcmp(g_kname[i], name)) c++;
    return c;
}

/* ── Case groups, one file each (run.sh defines CASES_<GROUP> for those present) ── */

#ifdef CASES_R2H2
#include "cases_r2h2.inc"
#endif
#ifdef CASES_R2M4
#include "cases_r2m4.inc"
#endif
#ifdef CASES_R2M5
#include "cases_r2m5.inc"
#endif
#ifdef CASES_R3M1
#include "cases_r3m1.inc"
#endif
#ifdef CASES_CHILDREN
#include "cases_children.inc"
#endif
#ifdef CASES_OWNRES
#include "cases_ownres.inc"
#endif
#ifdef CASES_LOAD
#include "cases_load.inc"
#endif
#ifdef CASES_WDGRACE
#include "cases_wdgrace.inc"
#endif
#ifdef CASES_TEARDOWN
#include "cases_teardown.inc"
#endif
#ifdef CASES_LIFECYCLE
#include "cases_lifecycle.inc"
#endif
#if defined(CASES_NVSNS) || defined(CASES_REGION)
/* The NVS wrappers of the tree under test, cut out of src/espm_syscall.c by run.sh, over the model of NVS in sim.c. They log
 * with the tag that file defines at its top. */
#include "nvs.h"
#include "esp_log.h"
static const char *TAG = "espm_sys";
#include NVS_WRAPPERS_INC
#endif
#ifdef CASES_NVSNS
#include "cases_nvsns.inc"
#endif
#ifdef CASES_REGION
/* The "region" group runs those wrappers inside a task of the model, so it comes after them. */
#include "cases_region.inc"
#endif

int main(int argc, char **argv)
{
    const char *only = (argc > 1 && argv[1][0]) ? argv[1] : NULL;
    bool verbose = getenv("V") != NULL;
    int ran = 0, failed = 0;

    for (int i = 0; i < g_ncases; i++) {
        if (only && strcmp(only, g_cases[i].name)) continue;
        ran++;
        FILE *log = tmpfile();
        fflush(stdout); fflush(stderr);
        pid_t p = fork();
        if (p == 0) {
            dup2(fileno(log), 2);
            sim_reset();
            g_fails = 0; g_kn = 0;
            int r = g_cases[i].fn();
            if (sim_would_block || sim_deadlock || sim_bad_give) {
                fprintf(stderr, "  SIM: the model met a lock it cannot schedule (block=%d "
                        "deadlock=%d bad_give=%d): the verdict is not trustworthy\n",
                        sim_would_block, sim_deadlock, sim_bad_give);
                r = 1;
            }
            fflush(stderr);
            _exit(r ? 1 : 0);
        }
        int st = 0;
        waitpid(p, &st, 0);
        bool ok = WIFEXITED(st) && WEXITSTATUS(st) == 0;
        if (WIFSIGNALED(st)) printf("FAIL %-36s killed by signal %d\n", g_cases[i].name, WTERMSIG(st));
        else                 printf("%s %-36s\n", ok ? "PASS" : "FAIL", g_cases[i].name);
        if (!ok || verbose) {
            char line[512];
            rewind(log);
            while (fgets(line, sizeof(line), log)) {
                if (!ok && !verbose && !strstr(line, "EXPECT") && !strstr(line, "SIM:")) continue;
                printf("       | %s", line);
            }
        }
        fclose(log);
        if (!ok) failed++;
    }
    printf("# tasks: %d case(s), %d failed\n", ran, failed);
    return failed != 0;
}
