/* SPDX-License-Identifier: MIT */
/*
 * sim.c - the one-thread FreeRTOS model described in sim.h.
 */
#define _GNU_SOURCE
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim.h"
#include "nvs.h"

#define MAX_TASKS 64

struct sim_mutex {
    sim_task_t *holder;
    sim_task_t *pending;    /* a new task waiting for this mutex to be given */
};

static sim_task_t g_tasks[MAX_TASKS];
static int        g_ntasks;

sim_task_t *sim_cur;
uint32_t    sim_now;
int         sim_cores = 2;
bool        sim_preempt_children;
bool        sim_run_main_tasks;
void      (*sim_delay_hook)(TickType_t);
int         sim_delay_limit;
int         sim_delay_count;
jmp_buf     sim_escape;

int sim_stale_notify, sim_stale_delete, sim_assert_fail;
int sim_would_block, sim_deadlock, sim_bad_give, sim_creates;
int sim_forced_deletes, sim_died_holding;
bool sim_coroutines;
int sim_ipi_ticks;
int sim_suspended;
int sim_takes_in_trampoline;
int sim_deleted_unparked;                           /* vTaskDelete of a task flagged in_trampoline that has not run vTaskSuspend(NULL) yet */
void (*sim_notify_hook)(TaskHandle_t target);       /* run by xTaskNotifyGive once the count moved: "the task is between the notify and the suspend of its trampoline" */
void (*sim_take_hook)(void);                        /* run by a ulTaskNotifyTake with a finite wait that found nothing, once the time moved */

#define MAX_MUTEXES 16
static struct sim_mutex *g_mutexes[MAX_MUTEXES];
static int               g_nmutex;

size_t sim_strlcpy(char *dst, const char *src, size_t n)
{
    size_t len = strlen(src);
    if (n) {
        size_t c = (len >= n) ? n - 1 : len;
        memcpy(dst, src, c);
        dst[c] = '\0';
    }
    return len;
}

void sim_log(char lvl, const char *tag, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "    [%c] %s: ", lvl, tag);
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
}

sim_task_t *sim_new_task(const char *name)
{
    sim_task_t *t = &g_tasks[g_ntasks++];
    memset(t, 0, sizeof(*t));
    snprintf(t->name, sizeof(t->name), "%s", name);
    t->alive = true;
    return t;
}

/* ── NVS: (namespace, key) -> blob, in memory. Declared in stubs/nvs.h and sim.h. ───────────────────────────── */

#define NVS_ENTRIES 32
#define NVS_HANDLES 8
#define NVS_SPACES  16

static struct { char ns[32]; char key[32]; uint8_t data[64]; size_t len; bool used; } g_nvs[NVS_ENTRIES];
static struct { char ns[32]; bool open, rw; } g_nvs_h[NVS_HANDLES];
static char g_nvs_space[NVS_SPACES][32];        /* namespaces that exist: a read-write open creates one */
static int  g_nvs_nspaces;

int  sim_nvs_opens;
char sim_nvs_last_ns[32];
void (*sim_nvs_hook)(void);

static void nvs_reset(void)
{
    memset(g_nvs, 0, sizeof(g_nvs));
    memset(g_nvs_h, 0, sizeof(g_nvs_h));
    memset(g_nvs_space, 0, sizeof(g_nvs_space));
    g_nvs_nspaces = 0;
    sim_nvs_opens = 0;
    sim_nvs_last_ns[0] = '\0';
    sim_nvs_hook = NULL;
}

static int nvs_find(const char *ns, const char *key)
{
    for (int i = 0; i < NVS_ENTRIES; i++)
        if (g_nvs[i].used && !strcmp(g_nvs[i].ns, ns) && !strcmp(g_nvs[i].key, key)) return i;
    return -1;
}

int sim_nvs_value(const char *ns, const char *key, void *buf, size_t cap)
{
    int i = nvs_find(ns, key);
    if (i < 0) return -1;
    if (buf && cap) memcpy(buf, g_nvs[i].data, g_nvs[i].len < cap ? g_nvs[i].len : cap);
    return (int)g_nvs[i].len;
}

esp_err_t nvs_open(const char *name, nvs_open_mode_t mode, nvs_handle_t *out)
{
    sim_nvs_opens++;
    if (sim_nvs_hook) sim_nvs_hook();               /* the task is inside the NVS call: this is where another context acts */
    sim_strlcpy(sim_nvs_last_ns, name ? name : "", sizeof(sim_nvs_last_ns));
    if (!name || !name[0] || strlen(name) > 15) return ESP_ERR_NVS_INVALID_NAME;

    bool known = false;
    for (int i = 0; i < g_nvs_nspaces; i++) if (!strcmp(g_nvs_space[i], name)) known = true;
    if (!known) {
        if (mode == NVS_READONLY) return ESP_ERR_NVS_NOT_FOUND;
        if (g_nvs_nspaces >= NVS_SPACES) return ESP_FAIL;
        sim_strlcpy(g_nvs_space[g_nvs_nspaces++], name, sizeof(g_nvs_space[0]));
    }
    for (int i = 0; i < NVS_HANDLES; i++) {
        if (g_nvs_h[i].open) continue;
        g_nvs_h[i].open = true;
        g_nvs_h[i].rw   = (mode == NVS_READWRITE);
        sim_strlcpy(g_nvs_h[i].ns, name, sizeof(g_nvs_h[i].ns));
        *out = (nvs_handle_t)(i + 1);
        return ESP_OK;
    }
    return ESP_FAIL;
}

static bool nvs_valid(nvs_handle_t h) { return h >= 1 && h <= NVS_HANDLES && g_nvs_h[h - 1].open; }

esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *value, size_t length)
{
    if (!nvs_valid(h)) return ESP_ERR_NVS_INVALID_HANDLE;
    if (!g_nvs_h[h - 1].rw) return ESP_ERR_NVS_READ_ONLY;
    if (!key || !key[0] || strlen(key) > 15) return ESP_ERR_NVS_KEY_TOO_LONG;
    if (length > sizeof(g_nvs[0].data)) return ESP_ERR_NVS_INVALID_LENGTH;
    const char *ns = g_nvs_h[h - 1].ns;
    int i = nvs_find(ns, key);
    if (i < 0) for (int j = 0; j < NVS_ENTRIES; j++) if (!g_nvs[j].used) { i = j; break; }
    if (i < 0) return ESP_FAIL;
    g_nvs[i].used = true;
    sim_strlcpy(g_nvs[i].ns, ns, sizeof(g_nvs[i].ns));
    sim_strlcpy(g_nvs[i].key, key, sizeof(g_nvs[i].key));
    memcpy(g_nvs[i].data, value, length);
    g_nvs[i].len = length;
    return ESP_OK;
}

esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out_value, size_t *length)
{
    if (!nvs_valid(h)) return ESP_ERR_NVS_INVALID_HANDLE;
    int i = nvs_find(g_nvs_h[h - 1].ns, key);
    if (i < 0) return ESP_ERR_NVS_NOT_FOUND;
    if (out_value) {
        if (*length < g_nvs[i].len) return ESP_ERR_NVS_INVALID_LENGTH;
        memcpy(out_value, g_nvs[i].data, g_nvs[i].len);
    }
    *length = g_nvs[i].len;
    return ESP_OK;
}

esp_err_t nvs_erase_key(nvs_handle_t h, const char *key)
{
    if (!nvs_valid(h)) return ESP_ERR_NVS_INVALID_HANDLE;
    if (!g_nvs_h[h - 1].rw) return ESP_ERR_NVS_READ_ONLY;
    int i = nvs_find(g_nvs_h[h - 1].ns, key);
    if (i < 0) return ESP_ERR_NVS_NOT_FOUND;
    g_nvs[i].used = false;
    return ESP_OK;
}

esp_err_t nvs_commit(nvs_handle_t h) { return nvs_valid(h) ? ESP_OK : ESP_ERR_NVS_INVALID_HANDLE; }
void      nvs_close(nvs_handle_t h)  { if (nvs_valid(h)) g_nvs_h[h - 1].open = false; }

void sim_reset(void)
{
    nvs_reset();
    memset(g_tasks, 0, sizeof(g_tasks));
    g_ntasks = 0;
    sim_now = 1000;
    sim_cores = 2;
    sim_preempt_children = sim_run_main_tasks = false;
    sim_delay_hook = NULL;
    sim_delay_limit = sim_delay_count = 0;
    sim_stale_notify = sim_stale_delete = sim_assert_fail = 0;
    sim_would_block = sim_deadlock = sim_bad_give = sim_creates = 0;
    sim_forced_deletes = sim_died_holding = 0;
    sim_coroutines = false;
    sim_ipi_ticks = 0;
    sim_suspended = 0;
    sim_takes_in_trampoline = 0;
    g_nmutex = 0;
    sim_cur = sim_new_task("dispatcher");
}

sim_task_t *sim_find(const char *name)
{
    for (int i = g_ntasks - 1; i >= 0; i--)
        if (!strcmp(g_tasks[i].name, name)) return &g_tasks[i];
    return NULL;
}

/* ── Coroutine tasks (sim_coroutines): a task on a stack of its own, resumable ────────────────────────────── */

#define CORO_STACK (256 * 1024)
static sim_task_t *g_coro_starting;

static void coro_entry(void)
{
    sim_task_t *t = g_coro_starting;
    t->fn(t->arg);
    t->alive = false;                   /* a task function must not return: treat it as an exit */
    swapcontext(&t->ctx, &t->back);     /* and it is never resumed */
}

/* Give a coroutine task the CPU until it yields, parks or ends. */
static void run_coro(sim_task_t *t)
{
    sim_task_t *prev = sim_cur;
    if (!t->alive) return;
    if (!t->started) {
        t->started = true;
        getcontext(&t->ctx);
        t->stack = malloc(CORO_STACK);
        t->ctx.uc_stack.ss_sp   = t->stack;
        t->ctx.uc_stack.ss_size = CORO_STACK;
        t->ctx.uc_link          = NULL;
        g_coro_starting         = t;
        makecontext(&t->ctx, coro_entry, 0);
    }
    t->ran    = true;
    t->parked = false;
    sim_cur   = t;
    swapcontext(&t->back, &t->ctx);
    sim_cur   = prev;
}

void sim_yield(void)
{
    sim_task_t *t = sim_cur;
    if (t->coro) swapcontext(&t->ctx, &t->back);
}

/* The turn the running context gives the other tasks when it sleeps: every coroutine that is not waiting for a notification
 * that has not come runs once, in creation order. */
static void sim_turn(void)
{
    for (int i = 0; i < g_ntasks; i++) {
        sim_task_t *t = &g_tasks[i];
        if (!t->coro || !t->alive || !t->started || t == sim_cur || t->suspended) continue;
        if (t->parked && !t->notif) continue;
        run_coro(t);
    }
}

void *sim_mutex_nth(int i) { return (i >= 0 && i < g_nmutex) ? (void *)g_mutexes[i] : NULL; }

/* Run a task in the caller's thread until it returns, deletes itself or parks. */
static void run_inline(sim_task_t *t)
{
    if (t->coro) { run_coro(t); return; }

    sim_task_t *prev = sim_cur;
    jmp_buf     jb;
    jmp_buf    *saved = t->exit_jb;

    sim_cur   = t;
    t->ran    = true;
    t->exit_jb = &jb;
    if (setjmp(jb) == 0) {
        t->fn(t->arg);
        t->alive = false;           /* a task function must not return: treat it as an exit */
    }
    t->exit_jb = saved;
    sim_cur    = prev;
}

void sim_run(sim_task_t *t) { run_inline(t); }

static BaseType_t create(TaskFunction_t fn, const char *name, UBaseType_t prio,
                         void *arg, TaskHandle_t *out, BaseType_t core, bool is_main)
{
    /* The kernel's configASSERT( taskVALID_CORE_ID( xCoreID ) || xCoreID == tskNO_AFFINITY ):
     * on the board it aborts and the chip reboots. */
    if (core != tskNO_AFFINITY && !(core >= 0 && core < sim_cores)) {
        sim_assert_fail++;
        return pdFAIL;
    }
    if (g_ntasks >= MAX_TASKS) return pdFAIL;

    sim_task_t *t = sim_new_task(name ? name : "");
    t->fn = fn; t->arg = arg; t->prio = prio; t->core = core;
    t->coro = sim_coroutines;
    sim_creates++;
    if (out) *out = t;              /* written before the task can run, as the kernel does */

    if (is_main ? sim_run_main_tasks : sim_preempt_children) {
        if (sim_cur->held) sim_cur->held->pending = t;   /* blocks on the creator's lock */
        else               run_inline(t);
    }
    return pdPASS;
}

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack,
                       void *arg, UBaseType_t prio, TaskHandle_t *out)
{
    (void)stack;
    return create(fn, name, prio, arg, out, tskNO_AFFINITY, false);
}

BaseType_t xTaskCreatePinnedToCore(TaskFunction_t fn, const char *name, uint32_t stack,
                                   void *arg, UBaseType_t prio, TaskHandle_t *out,
                                   BaseType_t core)
{
    (void)stack;
    return create(fn, name, prio, arg, out, core, true);
}

void vTaskDelete(TaskHandle_t h)
{
    sim_task_t *t = h ? (sim_task_t *)h : sim_cur;
    if (t == sim_cur) {             /* self delete: never returns */
        t->alive = false;
        if (t->coro) { swapcontext(&t->ctx, &t->back); return; }
        if (t->exit_jb) longjmp(*t->exit_jb, 1);
        return;                     /* the test's own context: nothing to unwind */
    }
    if (!t->alive) { sim_stale_delete++; return; }
    sim_forced_deletes++;
    if (t->in_trampoline && !t->suspended) sim_deleted_unparked++;      /* its vTaskSuspend(NULL) would now run on a deleted task */
    /* A task that takes a lock in a tight loop is, at an arbitrary instant, inside its section: if the lock is free the kill
     * lands there and the task dies holding it. If the deleting task holds the lock, the victim cannot be inside. */
    for (int i = 0; i < 2; i++) {
        struct sim_mutex *m = t->loops_on[i];
        if (m && !m->holder) { m->holder = t; t->held = m; sim_died_holding++; }
    }
    t->alive = false;
    /* On the other core the kernel only sends the yield request: the victim runs on until it is served (see sim.h). */
    if (t->other_core && sim_ipi_ticks > 0) t->window = sim_ipi_ticks;
}

/* A suspended task stays alive, with its handle valid, and is never scheduled again. A self suspend never returns. */
void vTaskSuspend(TaskHandle_t h)
{
    sim_task_t *t = h ? (sim_task_t *)h : sim_cur;
    if (!t->alive) { sim_stale_delete++; return; }
    t->suspended = true;
    sim_suspended++;
    if (t == sim_cur) {
        if (t->coro) { swapcontext(&t->ctx, &t->back); return; }
        if (t->exit_jb) longjmp(*t->exit_jb, 3);
        fprintf(stderr, "  SIM: vTaskSuspend(NULL) on a context that cannot be unwound: the case is wrong\n");
        abort();
    }
}

void vTaskDelay(TickType_t ticks)
{
    sim_now += ticks;
    for (int i = 0; i < g_ntasks; i++) {            /* the other core serves the yield requests while this one sleeps */
        if (g_tasks[i].window > 0) g_tasks[i].window = (g_tasks[i].window > (int)ticks) ? g_tasks[i].window - (int)ticks : 0;
    }
    sim_delay_count++;
    if (sim_delay_hook) sim_delay_hook(ticks);
    if (sim_coroutines && !sim_cur->coro) sim_turn();
    if (sim_delay_limit && sim_delay_count > sim_delay_limit) longjmp(sim_escape, 1);
}

TickType_t   xTaskGetTickCount(void)         { return sim_now; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return sim_cur; }

/* The state of a task. A query about a deleted task is misuse (the handle may be a freed TCB on the board): counted, and answered "suspended" so that
 * a stale handle is acted on and the counters show what it did, rather than hanging the model in a loop that waits for a state that never comes. */
eTaskState eTaskGetState(TaskHandle_t h)
{
    sim_task_t *t = h ? (sim_task_t *)h : sim_cur;
    if (!t->alive) { sim_stale_delete++; return eSuspended; }
    if (t->suspended) return eSuspended;
    return t == sim_cur ? eRunning : eReady;
}

UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t h) { (void)h; return 4096; }

/* The task a core is running: the calling context on core 0, and on core 1 a deleted task whose yield request is not served yet. */
TaskHandle_t xTaskGetCurrentTaskHandleForCore(BaseType_t core)
{
    if (core == 0) return sim_cur;
    for (int i = 0; i < g_ntasks; i++)
        if (g_tasks[i].window > 0) return &g_tasks[i];
    return NULL;
}

char *pcTaskGetName(TaskHandle_t h)
{
    sim_task_t *t = h ? (sim_task_t *)h : sim_cur;
    return t->name;
}

void vTaskSetThreadLocalStoragePointer(TaskHandle_t h, BaseType_t idx, void *v)
{
    sim_task_t *t = h ? (sim_task_t *)h : sim_cur;
    if (idx >= 0 && idx < 4) t->tls[idx] = v;
}

void *pvTaskGetThreadLocalStoragePointer(TaskHandle_t h, BaseType_t idx)
{
    sim_task_t *t = h ? (sim_task_t *)h : sim_cur;
    return (idx >= 0 && idx < 4) ? t->tls[idx] : NULL;
}

BaseType_t xTaskNotifyGive(TaskHandle_t h)
{
    sim_task_t *t = (sim_task_t *)h;
    if (!t->alive) { sim_stale_notify++; return pdFAIL; }
    t->notif++;
    if (sim_notify_hook) sim_notify_hook(h);
    return pdPASS;
}

uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t wait)
{
    sim_task_t *t = sim_cur;
    if (t->coro && wait == portMAX_DELAY) {             /* waits for ever: yield until a notification is pending */
        while (!t->notif) { t->parked = true; swapcontext(&t->ctx, &t->back); }
    }
    if (t->notif) {
        uint32_t n = t->notif;
        t->notif = clear ? 0 : n - 1;
        return n;
    }
    if (wait == portMAX_DELAY && t->exit_jb) {      /* waits for ever: park the task */
        t->parked = true;
        longjmp(*t->exit_jb, 2);
    }
    if (wait != portMAX_DELAY) {
        sim_now += wait;
        if (sim_take_hook) sim_take_hook();
    }
    return 0;
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    struct sim_mutex *m = calloc(1, sizeof(struct sim_mutex));
    if (g_nmutex < MAX_MUTEXES) g_mutexes[g_nmutex++] = m;
    return m;
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t h, TickType_t wait)
{
    struct sim_mutex *m = h;
    (void)wait;
    if (sim_cur->in_trampoline) sim_takes_in_trampoline++;      /* a lock taken by a task that is inside an exception trampoline */
    if (m->holder == sim_cur) { sim_deadlock++;    return pdFALSE; }
    if (m->holder)            { sim_would_block++; return pdFALSE; }
    m->holder    = sim_cur;
    sim_cur->held = m;
    return pdTRUE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t h)
{
    struct sim_mutex *m = h;
    if (m->holder != sim_cur) { sim_bad_give++; return pdFALSE; }
    m->holder = NULL;
    if (sim_cur->held == m) sim_cur->held = NULL;
    /* A victim still running on the other core takes the lock the moment it is free, then its core serves the yield request. */
    for (int i = 0; i < g_ntasks && !m->holder; i++) {
        sim_task_t *v = &g_tasks[i];
        if (v->window <= 0) continue;
        for (int k = 0; k < 2; k++) {
            if (v->loops_on[k] == m) { m->holder = v; v->held = m; sim_died_holding++; v->window = 0; break; }
        }
    }
    if (m->pending) {               /* the task that was waiting for this lock runs now */
        sim_task_t *t = m->pending;
        m->pending = NULL;
        run_inline(t);
    }
    return pdTRUE;
}

void vSemaphoreDelete(SemaphoreHandle_t h) { free(h); }
