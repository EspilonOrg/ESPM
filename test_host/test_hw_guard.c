/* SPDX-License-Identifier: MIT */
/*
 * Host tests for ESPM: pin guard, bus possession, release on kill.
 *
 * Compiles the REAL src/espm_registry.c (included below, so its statics are
 * reachable) and the REAL src/espm_hwguard.h against stub FreeRTOS/IDF
 * headers. Nothing here re-implements the logic under test.
 *
 * Build/run: ./run.sh   (one binary per target, see run.sh)
 */
#include "../src/espm_registry.c"

#include <assert.h>
#include <stdio.h>

/* ── stubs for everything registry.c links against ─────── */
static TaskHandle_t g_current;
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return g_current; }
void vTaskDelay(TickType_t t) { (void)t; }
void vTaskDelete(TaskHandle_t t) { (void)t; }
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (SemaphoreHandle_t)1; }
/* The registry's own mutex is the fake handle (void*)1 (always granted); the
 * SPI per-host mutexes (xSemaphoreCreateMutexStatic) are REAL pthread mutexes
 * so the SPI review tests can race threads. */
#include <pthread.h>
#include <time.h>
/* Host semaphores: one struct in the caller's StaticSemaphore_t storage.
 * kind 0 = mutex, kind 1 = binary semaphore (TWAI/RMT/1-Wire RX-done wakeups). */
/* magic: set by the Create*Static calls ONLY. A handle whose control block was
 * zeroed (memset of the storage that holds it) has no magic: using it FAILS and is
 * counted in g_sem_bad (a real FreeRTOS queue with a wiped block corrupts/crashes). */
#define HSEM_MAGIC 0x5e3a9c71u
typedef struct { unsigned magic; int kind; int count; pthread_mutex_t m; pthread_cond_t c; } hsem_t;
static int g_sem_bad;   /* uses of a wiped control block; the take/give then FAILS (never "works by accident") */
static int hsem_bad(hsem_t *h, const char *op) { if (h->magic == HSEM_MAGIC) return 0; g_sem_bad++; fprintf(stderr, "SEMAPHORE MISUSE: %s on a control block that was zeroed/destroyed\n", op); return 1; }
_Static_assert(sizeof(hsem_t) <= sizeof(StaticSemaphore_t), "hsem_t must fit StaticSemaphore_t");
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *b)
{ hsem_t *h = (hsem_t *)b; memset(h, 0, sizeof(*h)); h->magic = HSEM_MAGIC; h->kind = 0; pthread_mutex_init(&h->m, NULL); return (SemaphoreHandle_t)h; }
SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *b)
{ hsem_t *h = (hsem_t *)b; memset(h, 0, sizeof(*h)); h->magic = HSEM_MAGIC; h->kind = 1; pthread_mutex_init(&h->m, NULL); pthread_cond_init(&h->c, NULL); return (SemaphoreHandle_t)h; }
static void deadline(struct timespec *ts, TickType_t t)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec += t / 1000; ts->tv_nsec += (long)(t % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) { ts->tv_sec++; ts->tv_nsec -= 1000000000L; }
}
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t t)
{
    if (!s || s == (SemaphoreHandle_t)1) return 1;
    hsem_t *h = (hsem_t *)s; if (hsem_bad(h, "xSemaphoreTake")) return 0;
    struct timespec ts;
    if (h->kind == 0) {
        if (t == portMAX_DELAY) return pthread_mutex_lock(&h->m) == 0;
        deadline(&ts, t);
        return pthread_mutex_timedlock(&h->m, &ts) == 0;
    }
    int ok = 1;
    pthread_mutex_lock(&h->m);
    if (t == portMAX_DELAY) { while (!h->count) pthread_cond_wait(&h->c, &h->m); }
    else if (!h->count && t > 0) {
        deadline(&ts, t);
        while (!h->count && ok) ok = pthread_cond_timedwait(&h->c, &h->m, &ts) == 0;
    }
    int got = h->count; if (got) h->count = 0;
    pthread_mutex_unlock(&h->m);
    return got;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t s)
{
    if (!s || s == (SemaphoreHandle_t)1) return 1;
    hsem_t *h = (hsem_t *)s; if (hsem_bad(h, "xSemaphoreGive")) return 0;
    if (h->kind == 0) return pthread_mutex_unlock(&h->m) == 0;
    pthread_mutex_lock(&h->m); h->count = 1; pthread_cond_signal(&h->c); pthread_mutex_unlock(&h->m);
    return 1;
}
BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t s, BaseType_t *hp) { if (hp) *hp = 0; return xSemaphoreGive(s); }
BaseType_t xTaskNotifyGive(TaskHandle_t t) { (void)t; return 1; }
int esp_wifi_set_promiscuous(int on) { (void)on; return 0; }
int esp_wifi_set_mode(wifi_mode_t m) { (void)m; return 0; }
void espm_unload(espm_module_t *m) { (void)m; }
espm_err_t espm_watchdog_unregister(int h) { (void)h; return ESPM_OK; }
espm_err_t espm_watchdog_start(UBaseType_t p, BaseType_t c) { (void)p; (void)c; return ESPM_OK; }
void espm_watchdog_set_kill_cb(espm_watchdog_kill_cb_t cb) { (void)cb; }
void espm_ble_force_shutdown(void) {}
/* Bus driver removal stub: counts calls, can be made to fail, and records a
 * violation if it runs while the test marks a panic-safe (non-blocking)
 * context, which is where on_module_killed and _finish_teardown run. */
static int g_del_calls, g_del_rc, g_del_in_panic_ctx, g_del_violation, g_del_last_type, g_del_last_idx;
static int adc_bus_teardown(int idx);   /* the real one, from the ADC-CORE block (test_adc.h) */
static int real_bus_driver_delete(int type, int index);   /* the REAL dispatch, DRVDEL-CORE block (test_twai_rmt_ow.h) */
static int dac_bus_teardown(int ch);     /* From the DAC / PWM / PCNT blocks (test_dac_pwm_pcnt.h) */
static int pwm_bus_teardown(int ch);
static int pcnt_bus_teardown(int unit);
static int uart_bus_teardown(int port);  /* from the UARTX / I2CS blocks (test_slave_roles.h) */
static int i2c_bus_teardown(int port);
static int g_del_use_real;   /* TWAI/RMT/1-Wire end-to-end tests: route through the real espm_bus_driver_delete */
int espm_bus_driver_delete(int type, int index)
{
    if (g_del_use_real) {
        g_del_calls++; g_del_last_type = type; g_del_last_idx = index;
        if (g_del_in_panic_ctx) g_del_violation++;
        return real_bus_driver_delete(type, index);
    }
    if (type == ESPM_BUS_ADC) return adc_bus_teardown(index);   /* same mapping as espm_syscall.c (run.sh checks it) */
    g_del_calls++; g_del_last_type = type; g_del_last_idx = index;
    if (g_del_in_panic_ctx) g_del_violation++;
    return g_del_rc;
}
static void del_reset(void) { g_del_calls = g_del_rc = g_del_in_panic_ctx = g_del_violation = g_del_use_real = 0; }
void espm_panic_init(void) {}
espm_err_t espm_syscall_init(espm_sys_t *s) { (void)s; return ESPM_OK; }

static int g_fail, g_run;
#define CHECK(name, cond) do { g_run++; \
    if (cond) printf("  ok   %s\n", name); \
    else { g_fail++; printf("  FAIL %s\n", name); } } while (0)

#define A ((TaskHandle_t)0x1000)   /* main task of module "modA", slot 0 */
#define B ((TaskHandle_t)0x2000)   /* main task of module "modB", slot 1 */

static void reset_registry(void)
{
    memset(s_entries, 0, sizeof(s_entries));
    memset(&s_bus, 0, sizeof(s_bus));
    memset(s_children, 0, sizeof(s_children));
    del_reset();
    s_entries[0].state = ESPM_STATE_RUNNING; strcpy(s_entries[0].name, "modA"); s_entries[0].task = A;
    s_entries[1].state = ESPM_STATE_RUNNING; strcpy(s_entries[1].name, "modB"); s_entries[1].task = B;
    g_current = A;
}

/* Smallest free (not-forbidden, not already used) GPIO for the SPI test,
 * searched independently of the per-target hardcoded numbers in run.sh so
 * this test works unmodified on every target the harness adds. */
static int free_pin(const int *used, int n_used)
{
    for (int p = 0; p < GPIO_NUM_MAX; p++) {
        bool bad = false;
        for (int k = 0; k < (int)(sizeof(FORBIDDEN) / sizeof(FORBIDDEN[0])); k++)
            if (FORBIDDEN[k] == p) { bad = true; break; }
        for (int k = 0; k < n_used; k++)
            if (used[k] == p) { bad = true; break; }
        if (!bad) return p;
    }
    return -1;
}

/* ── (a) forbidden pins, per target ───────────────────── */
static void test_pins(void)
{
    printf("[a] pin guard (target %s, GPIO_NUM_MAX=%d)\n", TARGET_NAME, (int)GPIO_NUM_MAX);
    /* Every pin the table claims to forbid is refused by uart_init and
     * i2c_init, and nothing was claimed as a side effect. */
    int bad = 0, nforbid = 0;
    for (int p = 0; p < GPIO_NUM_MAX; p++) {
        bool forbidden = false;
        for (int k = 0; k < (int)(sizeof(FORBIDDEN) / sizeof(FORBIDDEN[0])); k++)
            if (FORBIDDEN[k] == p) forbidden = true;
        reset_registry();
        int ru = espm_hw_gate_uart(1, p, -1);
        int ri = espm_hw_gate_i2c(0, p, p);
        if (forbidden) {
            nforbid++;
            if (ru != -EPERM || ri != -EPERM) { bad++; printf("    pin %d not refused\n", p); }
            if (s_bus.owner[ESPM_BUS_UART][1] || s_bus.owner[ESPM_BUS_I2C][0]) { bad++; printf("    pin %d left a claim\n", p); }
        } else {
            if (ru != 0 || ri != 0) { bad++; printf("    pin %d wrongly refused (%d,%d)\n", p, ru, ri); }
        }
    }
    CHECK("forbidden pins refused by uart_init and i2c_init, others accepted", bad == 0 && nforbid > 0);
    reset_registry();
    CHECK("pin out of range refused", espm_hw_gate_uart(1, GPIO_NUM_MAX, -1) == -EPERM);
    CHECK("negative pin refused for i2c", espm_hw_gate_i2c(0, -1, 2) == -EPERM);
    CHECK("uart -1 (keep pin) allowed", espm_hw_gate_uart(1, -1, -1) == 0);
    CHECK("bad port -> -EINVAL", espm_hw_gate_uart(99, -1, -1) == -EINVAL);
}

/* ── (b) possession ───────────────────────────────────── */
static void test_possession(void)
{
    printf("[b] bus possession\n");
    reset_registry();
    CHECK("modA takes UART1", espm_hw_gate_uart(1, -1, -1) == 0);
    CHECK("modA re-init same port is idempotent", espm_hw_gate_uart(1, -1, -1) == 0);
    g_current = B;
    int rc = espm_hw_gate_uart(1, -1, -1);
    CHECK("modB on UART1 refused with -EBUSY (distinct code)", rc == -EBUSY);
    CHECK("modB on UART2 still fine", espm_registry_bus_claim(ESPM_BUS_UART, 2, NULL)  /* the bookkeeping needs a second UART on every chip: the registry call, not the gate (the port bound is in test_port_bounds.c) */ == 0);
    CHECK("modB on I2C0 fine (other bus type)", espm_hw_gate_i2c(0, 4, 5) == 0);
    g_current = A;
    CHECK("modA on I2C0 refused (held by modB)", espm_hw_gate_i2c(0, 4, 5) == -EBUSY);
    g_current = (TaskHandle_t)0x9999;
    CHECK("unattributable caller refused -EPERM", espm_hw_gate_uart(0, -1, -1) == -EPERM);
    /* a child task of modA resolves to modA */
    reset_registry();
    s_children[0].handle = (TaskHandle_t)0x1111; strcpy(s_children[0].owner, "modA");
    g_current = (TaskHandle_t)0x1111;
    CHECK("child task claims on behalf of its module", espm_hw_gate_uart(1, -1, -1) == 0 && s_bus.owner[ESPM_BUS_UART][1] == 1);
}

/* ── (c) release on kill / unload ─────────────────────── */
static void test_release(void)
{
    printf("[c] release of possession\n");
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1); espm_hw_gate_i2c(0, 4, 5);
    g_current = B; espm_registry_bus_claim(ESPM_BUS_UART, 2, NULL)  /* the bookkeeping needs a second UART on every chip: the registry call, not the gate (the port bound is in test_port_bounds.c) */;
    espm_registry_on_module_killed("modA", NULL);      /* panic-kill, not borrowed */
    /* Bus lifecycle: no eager free. The teardown completed (no borrower), so the
     * bus is DIRTY (driver still installed), not FREE. */
    CHECK("kill (no borrower): modA buses DIRTY, not FREE",
          s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_DIRTY && s_bus.owner[ESPM_BUS_I2C][0] == ESPM_BUS_DIRTY);
    CHECK("kill: modB untouched", s_bus.owner[ESPM_BUS_UART][2] == 2);
    g_current = B;
    CHECK("kill: modB takes UART1 through the DIRTY clean-up", espm_hw_gate_uart(1, -1, -1) == 0 && s_bus.owner[ESPM_BUS_UART][1] == 2);

    /* Panic path with a borrower: the teardown is deferred to the last
     * leaver. The bus must STAY HELD(modA) meanwhile (old behaviour freed it
     * here, which let another module reconfigure a bus a child was using). */
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1);
    s_entries[0].in_use = 1;
    espm_registry_on_module_killed("modA", NULL);
    CHECK("kill while borrowed: bus still HELD by modA (no eager release)",
          s_entries[0].state != ESPM_STATE_EMPTY && s_bus.owner[ESPM_BUS_UART][1] == 1);

    /* Deferred teardown completes via leave(): HELD -> DIRTY there. */
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1);
    s_entries[0].in_use = 1; s_entries[0].dying = true;
    espm_registry_leave("modA");
    CHECK("last leaver completes teardown: bus DIRTY, slot empty",
          s_entries[0].state == ESPM_STATE_EMPTY && s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_DIRTY);
}

/* ── (d) extended resource bits are cleared on unload ──────── */
static void test_family_cleanup(void)
{
    printf("[d] ESPM_RES bits 4-14 cleared by _cleanup_resources\n");
    const uint32_t all_family_bits = ESPM_RES_UART | ESPM_RES_I2C | ESPM_RES_SPI | ESPM_RES_ADC |
        ESPM_RES_TWAI | ESPM_RES_RMT | ESPM_RES_DAC | ESPM_RES_PWM | ESPM_RES_PCNT |
        ESPM_RES_I2S | ESPM_RES_CAMERA;
    CHECK("bits 4-14 are exactly 0x7ff0", all_family_bits == 0x7ff0u);
    CHECK("bits 0-3 unchanged", ESPM_RES_PROMISC == 1 && ESPM_RES_AP == 2 && ESPM_RES_BLE == 4 && ESPM_RES_USB == 8);
    reset_registry();
    s_entries[0].resources = all_family_bits | ESPM_RES_USB;
    _cleanup_resources(&s_entries[0]);
    CHECK("resources cleared after cleanup", s_entries[0].resources == 0);
}

/* ── (f) a failed driver bring-up gives the claim back ── */
static void test_init_failure(void)
{
    printf("[f] failed bring-up releases the claim it took\n");
    reset_registry();
    g_current = A;
    bool fresh = false;
    CHECK("gate claims UART1, reports it took the claim",
          espm_hw_gate_uart_x(1, -1, -1, &fresh) == 0 && fresh && s_bus.owner[ESPM_BUS_UART][1] == 1);
    CHECK("driver failure: rc passed through", espm_hw_init_result(ESPM_BUS_UART, 1, fresh, -1) == -1);
    CHECK("driver failure: UART1 free again", s_bus.owner[ESPM_BUS_UART][1] == 0);
    g_current = B;
    CHECK("modB can take UART1 after modA's failed init", espm_hw_gate_uart(1, -1, -1) == 0);

    /* Same for I2C. */
    reset_registry();
    g_current = A;
    espm_hw_gate_i2c_x(0, 4, 5, &fresh);
    espm_hw_init_result(ESPM_BUS_I2C, 0, fresh, -1);
    CHECK("I2C failure: port free again", s_bus.owner[ESPM_BUS_I2C][0] == 0);

    /* Success keeps the claim. */
    reset_registry();
    g_current = A;
    espm_hw_gate_uart_x(1, -1, -1, &fresh);
    CHECK("success: rc 0", espm_hw_init_result(ESPM_BUS_UART, 1, fresh, 0) == 0);
    CHECK("success: claim kept", s_bus.owner[ESPM_BUS_UART][1] == 1);

    /* Re-init of a port this module already runs: the gate must say it did NOT
     * take the claim (TOCTOU: no snapshot before the gate), so a failing second
     * attempt cannot pull the port from under the first, working, init. */
    CHECK("re-init: gate reports fresh=false",
          espm_hw_gate_uart_x(1, -1, -1, &fresh) == 0 && !fresh);
    espm_hw_init_result(ESPM_BUS_UART, 1, fresh, -1);
    CHECK("failed RE-init keeps the earlier claim", s_bus.owner[ESPM_BUS_UART][1] == 1);
    /* A refused gate never reports a claim taken. */
    g_current = B; fresh = true;
    CHECK("refused gate: fresh=false", espm_hw_gate_uart_x(1, -1, -1, &fresh) == -EBUSY && !fresh);

    /* Another module's release is a no-op. */
    g_current = B;
    espm_registry_bus_release(ESPM_BUS_UART, 1);
    CHECK("release by a non-owner does nothing", s_bus.owner[ESPM_BUS_UART][1] == 1);
}

/* ── (g) bus lifecycle ──── */
static void test_bus_lifecycle(void)
{
    printf("[g] bus lifecycle: deferred release, io_check, DIRTY, quarantine\n");
    bool fresh;

    /* T-M1a: A dies with a borrower alive, B must not get the bus. */
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1);
    s_entries[0].in_use = 1;
    espm_registry_on_module_killed("modA", NULL);
    g_current = B;
    CHECK("T-M1a: B gets -EBUSY on A's bus after A's kill (borrower alive)",
          espm_hw_gate_uart(1, -1, -1) == -EBUSY && s_bus.owner[ESPM_BUS_UART][1] == 1);

    /* T-M1b: io_check. A live holder passes; a child of a killed module and a
     * module with no claim get -EPERM. */
    reset_registry();
    s_children[0].handle = (TaskHandle_t)0x1111; strcpy(s_children[0].owner, "modA");
    g_current = A; espm_hw_gate_uart(1, -1, -1);
    g_current = (TaskHandle_t)0x1111;
    CHECK("T-M1b: child of a live holder passes io_check", espm_hw_io_check(ESPM_BUS_UART, 1) == 0);
    g_current = B;
    CHECK("T-M1b: module with no claim -> -EPERM", espm_hw_io_check(ESPM_BUS_UART, 1) == -EPERM);
    CHECK("T-M1b: unclaimed port -> -EPERM", espm_hw_io_check(ESPM_BUS_UART, 2) == -EPERM);
    CHECK("T-M1b: out of range index -> -EPERM", espm_hw_io_check(ESPM_BUS_UART, 99) == -EPERM &&
          espm_hw_io_check(99, 0) == -EPERM);
    s_entries[0].in_use = 1;
    g_current = A;   /* the faulting task is the main task */
    espm_registry_on_module_killed("modA", NULL);
    g_current = (TaskHandle_t)0x1111;
    CHECK("T-M1b: child of a killed module -> -EPERM (bus is still HELD(A))",
          s_bus.owner[ESPM_BUS_UART][1] == 1 && espm_hw_io_check(ESPM_BUS_UART, 1) == -EPERM);

    /* T-M1c: last borrower gone -> DIRTY, and B's claim removes the driver once. */
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1);
    s_entries[0].in_use = 1; s_entries[0].dying = true;
    espm_registry_leave("modA");
    CHECK("T-M1c: after the last borrower the bus is DIRTY (0xFE), not FREE",
          s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_DIRTY && g_del_calls == 0);
    g_current = B;
    CHECK("T-M1c: B's claim succeeds, fresh",
          espm_hw_gate_uart_x(1, -1, -1, &fresh) == 0 && fresh && s_bus.owner[ESPM_BUS_UART][1] == 2);
    CHECK("T-M1c: driver removed exactly once, for that bus",
          g_del_calls == 1 && g_del_last_type == ESPM_BUS_UART && g_del_last_idx == 1);
    CHECK("T-M1c: B re-init is idempotent, no second removal",
          espm_hw_gate_uart_x(1, -1, -1, &fresh) == 0 && !fresh && g_del_calls == 1);   /* T-M2a */
    CHECK("T-M1c: B's I/O is allowed", espm_hw_io_check(ESPM_BUS_UART, 1) == 0);
    /* failed bring-up after a cleaned DIRTY claim: back to FREE, driver gone */
    reset_registry();
    g_current = A; espm_hw_gate_i2c(0, 4, 5);
    espm_registry_on_module_killed("modA", NULL);
    g_current = B;
    espm_hw_gate_i2c_x(0, 4, 5, &fresh);
    espm_hw_init_result(ESPM_BUS_I2C, 0, fresh, -1);
    CHECK("T-M1c: failed bring-up on a cleaned bus -> FREE", s_bus.owner[ESPM_BUS_I2C][0] == 0 && g_del_calls == 1);

    /* T-M1d: removal fails -> QUARANTINED, nobody claims afterwards. */
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1);
    espm_registry_on_module_killed("modA", NULL);
    g_del_rc = -1;
    g_current = B;
    CHECK("T-M1d: failed removal -> -EBUSY and QUARANTINED (0xFF)",
          espm_hw_gate_uart_x(1, -1, -1, &fresh) == -EBUSY && !fresh &&
          s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_QUARANTINED && g_del_calls == 1);
    g_del_rc = 0;
    CHECK("T-M1d: still refused once removal would work again (until reboot)",
          espm_hw_gate_uart(1, -1, -1) == -EBUSY && g_del_calls == 1);
    g_current = A;   /* a fresh module now sitting in the dead owner's slot */
    s_entries[0].state = ESPM_STATE_RUNNING; strcpy(s_entries[0].name, "modA"); s_entries[0].task = A;
    CHECK("T-M1d: even the original slot cannot claim it",
          espm_hw_gate_uart(1, -1, -1) == -EBUSY);

    /* T-M2b: the panic-safe paths never call the driver removal. */
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1); espm_hw_gate_i2c(0, 4, 5);
    g_del_in_panic_ctx = 1;
    espm_registry_on_module_killed("modA", NULL);            /* -> _finish_teardown */
    CHECK("T-M2b: on_module_killed + _finish_teardown: no driver removal",
          g_del_calls == 0 && g_del_violation == 0 &&
          s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_DIRTY);
    reset_registry();
    g_current = A; espm_registry_bus_claim(ESPM_BUS_UART, 2, NULL)  /* the bookkeeping needs a second UART on every chip: the registry call, not the gate (the port bound is in test_port_bounds.c) */;
    s_entries[0].in_use = 1; g_del_in_panic_ctx = 1;
    espm_registry_on_module_killed("modA", NULL);            /* deferred */
    s_entries[0].in_use = 1;
    espm_registry_leave("modA");                             /* last leaver */
    CHECK("T-M2b: deferred path + last leaver: no driver removal",
          g_del_calls == 0 && g_del_violation == 0 &&
          s_bus.owner[ESPM_BUS_UART][2] == ESPM_BUS_DIRTY);
    g_del_in_panic_ctx = 0;

    /* T-M2c: a clean unload NEVER removes a driver (dispatcher context,
     * a wedged driver lock would freeze the fleet). HELD -> DIRTY, then the
     * next claim (claimer task) does the one removal. */
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1); espm_hw_gate_i2c(0, 4, 5);
    g_current = B; espm_registry_bus_claim(ESPM_BUS_UART, 2, NULL)  /* the bookkeeping needs a second UART on every chip: the registry call, not the gate (the port bound is in test_port_bounds.c) */;
    g_del_in_panic_ctx = 1;   /* here: "dispatcher, removal forbidden" */
    _release_buses_clean(&s_entries[0]);
    CHECK("T-M2c: clean unload: A's two buses DIRTY, B untouched",
          s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_DIRTY &&
          s_bus.owner[ESPM_BUS_I2C][0] == ESPM_BUS_DIRTY &&
          s_bus.owner[ESPM_BUS_UART][2] == 2);
    CHECK("T-M2c: clean unload never called driver_delete (dispatcher flag stays 0)",
          g_del_calls == 0 && g_del_violation == 0);
    g_del_in_panic_ctx = 0;
    g_current = B;
    CHECK("T-M2c: next claim (claimer task) removes the driver once, fresh",
          espm_hw_gate_uart_x(1, -1, -1, &fresh) == 0 && fresh &&
          s_bus.owner[ESPM_BUS_UART][1] == 2 && g_del_calls == 1 &&
          g_del_last_type == ESPM_BUS_UART && g_del_last_idx == 1);
    CHECK("T-M2c: other DIRTY bus still untouched until claimed",
          s_bus.owner[ESPM_BUS_I2C][0] == ESPM_BUS_DIRTY && g_del_calls == 1);
    /* full unload through the dispatcher-side chain: still no removal */
    reset_registry();
    g_current = A; espm_hw_gate_uart(1, -1, -1);
    g_del_in_panic_ctx = 1;
    _release_buses_clean(&s_entries[0]);
    _finish_teardown(&s_entries[0]);
    CHECK("T-M2c: _release_buses_clean + _finish_teardown: zero removal, bus DIRTY",
          g_del_calls == 0 && g_del_violation == 0 &&
          s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_DIRTY);
    g_del_in_panic_ctx = 0;

    /* T-H1b: a DIRTY claim from the BORROWED dispatcher task (a command
     * handler) must refuse -EAGAIN and never call driver_delete; from the
     * module's own task it does the removal. */
    {
        TaskHandle_t disp = (TaskHandle_t)0x3000;
        reset_registry();
        g_current = A; espm_hw_gate_uart(1, -1, -1);
        _release_buses_clean(&s_entries[0]);          /* A's bus -> DIRTY */
        s_entries[0].borrower = disp;                 /* handler runs on dispatcher */
        g_current = disp;
        CHECK("T-H1b: DIRTY claim on the borrowed dispatcher -> -EAGAIN, no driver_delete",
              espm_hw_gate_uart_x(1, -1, -1, &fresh) == -EAGAIN && !fresh && g_del_calls == 0);
        CHECK("T-H1b: bus stays DIRTY after the refusal",
              s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_DIRTY);
        g_current = A;                                /* same module, its own task */
        CHECK("T-H1b: same claim from the module's own task removes the driver once",
              espm_hw_gate_uart_x(1, -1, -1, &fresh) == 0 && fresh && g_del_calls == 1 &&
              s_bus.owner[ESPM_BUS_UART][1] == 1);
        /* borrowed context but a FREE bus: unchanged (no removal involved) */
        g_current = disp;
        CHECK("T-H1b: borrowed claim of a FREE bus still works (no removal)",
              espm_registry_bus_claim(ESPM_BUS_UART, 2, &fresh) == 0 && fresh && g_del_calls == 1);
    }

    /* Console port: refused, nothing claimed. */
    reset_registry();
    g_current = A;
    CHECK("console UART refused -EPERM, no claim left",
          espm_hw_gate_uart_x(ESPM_CONSOLE_UART_NUM, -1, -1, &fresh) == -EPERM && !fresh &&
          s_bus.owner[ESPM_BUS_UART][ESPM_CONSOLE_UART_NUM] == 0);
    CHECK("non-console UART still claimable", espm_hw_gate_uart(1, -1, -1) == 0);
    CHECK("sentinels stay above every slot", ESPM_REGISTRY_MAX + 1 < ESPM_BUS_DIRTY);
}

/* ── (h) SPI claim gate + transfer guard ─────────── */
static void test_spi_gate(void)
{
    printf("[h] SPI claim/gate (target %s)\n", TARGET_NAME);
    int used[4];
    int mosi = free_pin(used, 0); used[0] = mosi;
    int miso = free_pin(used, 1); used[1] = miso;
    int sclk = free_pin(used, 2); used[2] = sclk;
    int cs   = free_pin(used, 3); used[3] = cs;
    int bad_pin = (sizeof(FORBIDDEN) / sizeof(FORBIDDEN[0])) > 0 ? FORBIDDEN[0] : -1;
    CHECK("found 4 distinct free pins and 1 forbidden pin for the SPI test",
          mosi >= 0 && miso >= 0 && sclk >= 0 && cs >= 0 && bad_pin >= 0);

    reset_registry();
    CHECK("SPI1_HOST (flash bus, host 0) refused -EPERM, no claim left",
          espm_hw_gate_spi(0, mosi, miso, sclk, 0) == -EPERM &&
          s_bus.owner[ESPM_BUS_SPI][0] == 0);
    CHECK("host out of range -> -EINVAL",
          espm_hw_gate_spi(ESPM_BUS_INDEX_MAX, mosi, miso, sclk, 0) == -EINVAL);
    CHECK("mode > 3 -> -EINVAL, no claim taken",
          espm_hw_gate_spi(1, mosi, miso, sclk, 4) == -EINVAL &&
          s_bus.owner[ESPM_BUS_SPI][1] == 0);
    CHECK("forbidden mosi -> -EPERM, no claim taken",
          espm_hw_gate_spi(1, bad_pin, miso, sclk, 0) == -EPERM &&
          s_bus.owner[ESPM_BUS_SPI][1] == 0);
    CHECK("forbidden miso -> -EPERM",
          espm_hw_gate_spi(1, mosi, bad_pin, sclk, 0) == -EPERM);
    CHECK("forbidden sclk -> -EPERM",
          espm_hw_gate_spi(1, mosi, miso, bad_pin, 0) == -EPERM);

    bool fresh = false;
    CHECK("modA claims SPI host 1, reports fresh",
          espm_hw_gate_spi_x(1, mosi, miso, sclk, 0, &fresh) == 0 && fresh &&
          s_bus.owner[ESPM_BUS_SPI][1] == 1);
    CHECK("modA re-init on the same host is idempotent, not fresh",
          espm_hw_gate_spi_x(1, mosi, miso, sclk, 0, &fresh) == 0 && !fresh);
    g_current = B;
    CHECK("modB refused on host 1 with -EBUSY (distinct from -EPERM)",
          espm_hw_gate_spi(1, mosi, miso, sclk, 0) == -EBUSY);
    CHECK("modB free to claim host 2 (gate does not know per-chip SPI3 "
          "existence, deferred to spi_bus_initialize on the real driver)",
          espm_hw_gate_spi(2, mosi, miso, sclk, 0) == 0);
    g_current = A;

    /* transfer guard: io_check first, then cs pin, then the length cap. */
    CHECK("owner + valid cs + len at the cap: allowed",
          espm_hw_spi_check_transfer(1, cs, ESPM_SPI_PAYLOAD_MAX) == 0);
    CHECK("owner + cs=-1 (module drives CS itself): allowed, no pin check",
          espm_hw_spi_check_transfer(1, -1, 16) == 0);
    CHECK("len one over the cap -> -EINVAL",
          espm_hw_spi_check_transfer(1, cs, ESPM_SPI_PAYLOAD_MAX + 1) == -EINVAL);
    CHECK("forbidden cs pin -> -EPERM",
          espm_hw_spi_check_transfer(1, bad_pin, 16) == -EPERM);
    g_current = B;
    CHECK("non-owner refused -EPERM before any pin/len check",
          espm_hw_spi_check_transfer(1, cs, 16) == -EPERM);
    g_current = A;
    CHECK("unclaimed host -> -EPERM",
          espm_hw_spi_check_transfer(3, cs, 16) == -EPERM);
}

/* ERRMAP-CORE: esp_err_t -> -errno, shared by every wrapper block below */
#include "spi_stub.h"
#ifndef ESP_ERR_NO_MEM
#define ESP_ERR_NO_MEM 0x101
#endif
#include ERRMAP_CORE_INC
#include "test_spi_review.h"
#include "test_adc.h"
#include "test_twai_rmt_ow.h"
#include "test_dac_pwm_pcnt.h"
#include "test_slave_roles.h"
#include "test_gpio.h"
#include "test_errmap.h"

int main(void)
{
    test_pins();
    test_possession();
    test_release();
    test_family_cleanup();
    test_init_failure();
    test_bus_lifecycle();
    test_spi_gate();
    test_spi_review();
    test_adc();
    test_twai_rmt_ow();
    test_dac_pwm_pcnt();
    test_slave_roles();
    test_gpio_abi();
    test_gpio_errno();
    test_errmap();
    printf("%s: %d/%d\n", g_fail ? "FAILED" : "PASSED", g_run - g_fail, g_run);
    return g_fail ? 1 : 0;
}
