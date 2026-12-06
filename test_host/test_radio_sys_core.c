/* SPDX-License-Identifier: MIT */
/* CORE-BLOCKS: TICKS-CORE MUTEXGIVE-CORE GATT-CORE */
/*
 * Timeouts, mutex_give and the GATT context (notification ring, late callbacks).
 * run.sh cuts the blocks out of src/espm_syscall.c and compiles them VERBATIM below, against a fake FreeRTOS
 * whose semaphores are counters.
 */
#define xTaskGetCurrentTaskHandle harness_current_task   /* the harness fixes it at 1; this test moves it */
#include "radio_fakes.h"
#undef xTaskGetCurrentTaskHandle
#include "freertos/semphr.h"

#define configTICK_RATE_HZ 100
#define ESPM_GATT_TIMEOUT_MS 10000
#define BLE_HS_ATT_ERR(x) 0
typedef struct fsem { int count, max, holder; } fsem_t;
static fsem_t  g_sems[8]; static int g_nsems;
static int     g_cur_task = 1;

static SemaphoreHandle_t mk(int max) { fsem_t *s = &g_sems[g_nsems++]; s->count = 0; s->max = max; s->holder = 0; return s; }
SemaphoreHandle_t xSemaphoreCreateBinary(void) { return mk(1); }
SemaphoreHandle_t xSemaphoreCreateMutex(void)  { fsem_t *s = mk(1); s->count = 1; return s; }
SemaphoreHandle_t xSemaphoreCreateCounting(int max, int init) { fsem_t *s = mk(max); s->count = init; return s; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t h, TickType_t t) { (void)t; fsem_t *s = h; if (s->count > 0) { s->count--; s->holder = g_cur_task; return pdTRUE; } return pdFALSE; }
static int g_gives, g_bad_gives;
BaseType_t xSemaphoreGive(SemaphoreHandle_t h)
{
    fsem_t *s = h; g_gives++;
    if (s->holder && s->holder != g_cur_task) g_bad_gives++;   /* the kernel's configASSERT */
    s->holder = 0;
    if (s->count >= s->max) return pdFALSE;
    s->count++; return pdTRUE;
}
TaskHandle_t xSemaphoreGetMutexHolder(SemaphoreHandle_t h) { fsem_t *s = h; return s->holder ? (TaskHandle_t)(intptr_t)s->holder : NULL; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (TaskHandle_t)(intptr_t)g_cur_task; }

#include TICKS_CORE_INC
#include MUTEXGIVE_CORE_INC
#include GATT_CORE_INC

static int fails;
#define CK(c, ...) do { if (!(c)) { fails++; printf("  FAIL: " __VA_ARGS__); putchar('\n'); } } while (0)

int main(void)
{
    printf("[sys-core]\n"); (void)g_run; (void)g_fail;
    /* W-4: the values the audit measured (HZ 100) */
    CK(espm_ms_to_ticks(42949673u) == 4294967u, "42949673 ms -> %u ticks, expected 4294967 (was 0)", (unsigned)espm_ms_to_ticks(42949673u));
    CK(espm_ms_to_ticks(50000000u) == 5000000u, "50000000 ms -> %u ticks, expected 5000000", (unsigned)espm_ms_to_ticks(50000000u));
    CK(espm_ms_to_ticks(UINT32_MAX) == portMAX_DELAY, "UINT32_MAX must wait for ever");
    CK(espm_ms_to_ticks(0) == 0 && espm_ms_to_ticks(1000) == 100, "plain values changed");

    /* W-3: a give by a task that does not hold the mutex is dropped */
    SemaphoreHandle_t m = xSemaphoreCreateMutex();
    g_cur_task = 1; xSemaphoreTake(m, 0);
    g_cur_task = 2; wrap_mutex_give(m);
    CK(g_bad_gives == 0, "mutex_give from a non-holder reached the kernel (%d)", g_bad_gives);
    g_cur_task = 1; wrap_mutex_give(m);
    CK(((fsem_t *)m)->count == 1, "the holder's give was dropped");

    /* Y-5: four notifications into the ring, then polls: newest three, in order; a 5th is the 5th */
    SemaphoreHandle_t dummy = NULL; (void)dummy;
    CK(gatt_ctx_init(), "ctx init");
    uint8_t d[1]; uint16_t h; size_t l; uint8_t b[8];
    for (uint8_t i = 1; i <= 4; i++) { d[0] = i; notif_push(i, d, 1); }
    uint8_t got[8]; int n = 0;
    while (xSemaphoreTake(s_notif_sem, 0) == pdTRUE) { l = sizeof(b); if (!notif_pop(&h, b, &l)) break; got[n++] = b[0]; }
    CK(n == 3 && got[0] == 2 && got[1] == 3 && got[2] == 4, "ring returned %d entries starting %d (expected 2,3,4)", n, n ? got[0] : -1);
    d[0] = 5; notif_push(5, d, 1);
    xSemaphoreTake(s_notif_sem, 0); l = sizeof(b); notif_pop(&h, b, &l);
    CK(b[0] == 5, "the 5th notification came back as %d", b[0]);
    CK(s_notif_dropped == 1, "dropped counter %u", (unsigned)s_notif_dropped);

    /* Y-2 / Y-10: a callback of an operation the module has left writes nowhere */
    espm_ble_service_t dummy_svc[2]; (void)dummy_svc;
    uint8_t rb[4] = {0};
    uint32_t g = gatt_op_open();
    s_gatt.rbuf = rb; s_gatt.rcap = 4;
    CK(gatt_cb_enter((void *)(uintptr_t)g), "current callback refused");
    gatt_cb_leave();
    (void)gatt_op_close();                         /* the wait timed out */
    CK(s_gatt.rbuf == NULL && s_gatt.out == NULL && s_gatt.cap == 0, "buffers not withdrawn together");
    CK(!gatt_cb_enter((void *)(uintptr_t)g), "a late callback was let in after the operation closed");
    uint32_t g2 = gatt_op_open();
    CK(!gatt_cb_enter((void *)(uintptr_t)g), "a late callback of op %u was let into op %u", (unsigned)g, (unsigned)g2);

    printf(fails ? "  %d FAILED\n" : "  all ok\n", fails);
    return fails != 0;
}
