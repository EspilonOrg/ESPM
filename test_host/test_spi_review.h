/* SPDX-License-Identifier: MIT */
/*
 * SPI review fixes: SPI host mutex, transfer
 * completion, error translation, i2c cap. The SPI block of src/espm_syscall.c
 * is EXTRACTED between its SPI-CORE markers by run.sh (not re-implemented) and
 * compiled here against a fake SPI driver. What this cannot show (a real DMA
 * engine writing into a freed buffer) is not verified on hardware.
 */
#define ESPM_SPI_LOCK_TEARDOWN_MS 300u
#include "spi_stub.h"
#include <unistd.h>

/* ── fake driver ─────────────────────────────────────── */
static pthread_mutex_t g_drv = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_drv_cv = PTHREAD_COND_INITIALIZER;
static int g_add_total, g_add_by_cs[64 + 1], g_remove_calls, g_free_calls, g_init_calls;
static int g_init_rc;
static esp_err_t g_queue_rc;   /* spi_device_queue_trans result (ESP_OK = enqueue) */
static int g_inflight, g_max_inflight, g_uaf, g_queue_calls;
static int g_bad_result_timeout;   /* get_trans_result called with a finite timeout */
static int g_block_result;         /* 1: get_trans_result parks until released */
static int g_parked;

void *heap_caps_malloc(size_t n, uint32_t c) { (void)c; return malloc(n); }
/* Buffers owned by an enqueued transaction (the DMA "owns" them until
 * get_trans_result returns). Freeing one of these = use-after-free. */
static const void *g_owned[16];
static void owned_add(const void *p) { if (p) for (int i = 0; i < 16; i++) if (!g_owned[i]) { g_owned[i] = p; return; } }
static void owned_del(const void *p) { for (int i = 0; i < 16; i++) if (p && g_owned[i] == p) g_owned[i] = NULL; }
static void (*g_free_hook)(void *);   /* lets a test see WHEN a buffer is freed */
void heap_caps_free(void *p)
{
    if (g_free_hook) g_free_hook(p);
    pthread_mutex_lock(&g_drv);
    for (int i = 0; i < 16; i++) if (p && g_owned[i] == p) g_uaf++;
    pthread_mutex_unlock(&g_drv);
    free(p);
}
esp_err_t spi_bus_initialize(spi_host_device_t h, const spi_bus_config_t *c, int d)
{ (void)h; (void)c; (void)d; g_init_calls++; return g_init_rc; }
esp_err_t spi_bus_free(spi_host_device_t h) { (void)h; g_free_calls++; return ESP_OK; }
esp_err_t spi_bus_add_device(spi_host_device_t h, const spi_device_interface_config_t *c, spi_device_handle_t *d)
{
    (void)h;
    usleep(300);   /* widen the window between "look up" and "record" */
    pthread_mutex_lock(&g_drv);
    g_add_total++; g_add_by_cs[c->spics_io_num + 1 >= 0 && c->spics_io_num + 1 < 65 ? c->spics_io_num + 1 : 0]++;
    pthread_mutex_unlock(&g_drv);
    *d = malloc(1);
    return ESP_OK;
}
esp_err_t spi_bus_remove_device(spi_device_handle_t d) { g_remove_calls++; free(d); return ESP_OK; }
static __thread spi_transaction_t *g_my_t;
esp_err_t spi_device_queue_trans(spi_device_handle_t d, spi_transaction_t *t, TickType_t to)
{
    (void)d; (void)to;
    if (g_queue_rc != ESP_OK) return g_queue_rc;   /* ERRMAP tests: the driver refuses before enqueuing */
    pthread_mutex_lock(&g_drv);
    g_my_t = t; owned_add(t->tx_buffer); owned_add(t->rx_buffer);
    g_queue_calls++; g_inflight++;
    if (g_inflight > g_max_inflight) g_max_inflight = g_inflight;
    pthread_mutex_unlock(&g_drv);
    return ESP_OK;
}
esp_err_t spi_device_get_trans_result(spi_device_handle_t d, spi_transaction_t **rt, TickType_t to)
{
    (void)d;
    /* A finite timeout models "gave up while the DMA is still running":
     * the transaction stays in flight, the caller's buffers are still owned
     * by the hardware. */
    if (to != portMAX_DELAY) { g_bad_result_timeout++; return ESP_ERR_TIMEOUT; }
    pthread_mutex_lock(&g_drv);
    if (g_block_result) { g_parked++; while (g_block_result) pthread_cond_wait(&g_drv_cv, &g_drv); g_parked--; }
    pthread_mutex_unlock(&g_drv);
    usleep(200);
    (void)rt;
    pthread_mutex_lock(&g_drv);
    g_inflight--; if (g_my_t) { owned_del(g_my_t->tx_buffer); owned_del(g_my_t->rx_buffer); }
    pthread_mutex_unlock(&g_drv);
    return ESP_OK;
}
/* The fake DMA "writes" rx at queue time is not possible (no t pointer kept),
 * so rx content is checked via the bounce copy path only as a length/rc test. */

#include SPI_CORE_INC

static void drv_reset(void)
{
    g_add_total = g_remove_calls = g_free_calls = g_init_calls = 0;
    memset(g_add_by_cs, 0, sizeof(g_add_by_cs));
    g_init_rc = 0; g_inflight = g_max_inflight = g_uaf = g_queue_calls = 0;
    g_bad_result_timeout = g_block_result = g_parked = 0;
    memset(s_spi, 0, sizeof(s_spi)); memset(g_owned, 0, sizeof(g_owned));
    spi_locks_init();
    for (int i = 0; i < ESPM_BUS_INDEX_MAX; i++) {  /* a previous test may leave one held */
        if (xSemaphoreTake(s_spi_lock[i], 0)) xSemaphoreGive(s_spi_lock[i]);
    }
}

typedef struct { int cs[3]; int iters; int bad; } worker_t;
static void *worker(void *arg)
{
    worker_t *w = arg;
    uint8_t tx[8] = {1,2,3,4,5,6,7,8}, rx[8];
    for (int i = 0; i < w->iters; i++)
        for (int k = 0; k < 3; k++)
            if (wrap_spi_transfer(1, w->cs[k], tx, rx, sizeof(tx), 5000) != 0) w->bad++;
    return NULL;
}
typedef struct { int cs; uint32_t to; int rc; } one_t;
static void *one(void *arg)
{
    one_t *o = arg; uint8_t tx[4] = {0};
    o->rc = wrap_spi_transfer(1, o->cs, tx, NULL, sizeof(tx), o->to);
    return NULL;
}
static void wait_parked(int n) { for (int i = 0; i < 2000 && g_parked < n; i++) usleep(1000); }

static void test_spi_review(void)
{
    printf("[i] SPI review: SPI mutex, completion, errors, i2c cap (target %s)\n", TARGET_NAME);
    int used[6], mosi, miso, sclk, cs1, cs2;
    used[0] = mosi = free_pin(used, 0);
    used[1] = miso = free_pin(used, 1);
    used[2] = sclk = free_pin(used, 2);
    used[3] = cs1  = free_pin(used, 3);
    used[4] = cs2  = free_pin(used, 4);
    CHECK("5 distinct free pins", cs2 >= 0 && mosi >= 0);

    /* -- two threads of ONE module, spi_get_device via transfer -- */
    reset_registry(); drv_reset();
    CHECK("spi_init host 1 ok", wrap_spi_init(1, mosi, miso, sclk, 1000000, 0) == 0);
    worker_t w1 = {{cs1, cs2, -1}, 40, 0}, w2 = {{-1, cs2, cs1}, 40, 0};
    pthread_t t1, t2;
    pthread_create(&t1, NULL, worker, &w1); pthread_create(&t2, NULL, worker, &w2);
    pthread_join(t1, NULL); pthread_join(t2, NULL);
    CHECK("all 240 transfers rc=0", w1.bad == 0 && w2.bad == 0);
    CHECK("exactly 1 device created per cs_pin (3 total)",
          g_add_total == 3 && g_add_by_cs[cs1 + 1] == 1 && g_add_by_cs[cs2 + 1] == 1 && g_add_by_cs[0] == 1);
    CHECK("never more than 1 transaction in flight per host", g_max_inflight == 1);
    CHECK("get_trans_result never given a finite timeout", g_bad_result_timeout == 0);
    CHECK("no buffer freed while a transaction is enqueued (UAF)", g_uaf == 0);

    /* -- timeout_ms bounds ONLY the acquisition -- */
    drv_reset(); reset_registry();
    wrap_spi_init(1, mosi, miso, sclk, 1000000, 0);
    g_block_result = 1;
    one_t a = {cs1, 5000, 99}, b = {cs1, 50, 99};
    pthread_create(&t1, NULL, one, &a);
    wait_parked(1);
    CHECK("first transfer is parked inside get_trans_result", g_parked == 1 && g_inflight == 1);
    one(&b);
    CHECK("second transfer, lock busy, -ETIMEDOUT after its own timeout", b.rc == -ETIMEDOUT);
    CHECK("the timed-out caller queued nothing and freed nothing under DMA",
          g_queue_calls == 1 && g_uaf == 0);

    /* -- teardown: bounded wait, bus stays dirty when a transfer is live -- */
    int trc = spi_bus_teardown(1);
    CHECK("teardown under a live transfer gives up (-EBUSY, never -1 == -EPERM), does not hang", trc == -EBUSY);
    CHECK("teardown that gave up touched nothing (no remove/free, state kept)",
          g_remove_calls == 0 && g_free_calls == 0 && s_spi[1].active);

    /* -- possession re-checked AFTER the lock: bus handed on while we waited -- */
    one_t c = {cs1, 5000, 99};
    pthread_create(&t2, NULL, one, &c);
    usleep(50000);                               /* c is now blocked on the lock */
    espm_registry_bus_release(ESPM_BUS_SPI, 1);  /* module loses the bus meanwhile */
    pthread_mutex_lock(&g_drv); g_block_result = 0; pthread_cond_broadcast(&g_drv_cv); pthread_mutex_unlock(&g_drv);
    pthread_join(t1, NULL); pthread_join(t2, NULL);
    CHECK("first transfer completed rc=0 after release", a.rc == 0);
    CHECK("waiter re-checked possession after the lock: -EPERM, nothing queued",
          c.rc == -EPERM && g_queue_calls == 1);

    /* -- teardown now succeeds and frees in order -- */
    trc = spi_bus_teardown(1);
    CHECK("teardown with the host idle: rc 0, device then bus removed",
          trc == 0 && g_remove_calls == 1 && g_free_calls == 1 && !s_spi[1].active);

    /* -- error translation -- */
    reset_registry(); drv_reset();
    g_init_rc = ESP_ERR_INVALID_ARG;
    CHECK("spi_bus_initialize INVALID_ARG (no SPI3) -> -EINVAL, claim returned",
          wrap_spi_init(2, mosi, miso, sclk, 1000000, 0) == -EINVAL &&
          s_bus.owner[ESPM_BUS_SPI][2] == 0);
    g_init_rc = ESP_ERR_INVALID_STATE;
    CHECK("spi_bus_initialize INVALID_STATE -> -EBUSY, claim returned",
          wrap_spi_init(2, mosi, miso, sclk, 1000000, 0) == -EBUSY &&
          s_bus.owner[ESPM_BUS_SPI][2] == 0);
    g_init_rc = ESP_FAIL;
    CHECK("other driver failure -> -EIO (never -1 == -EPERM), claim returned",
          wrap_spi_init(2, mosi, miso, sclk, 1000000, 0) == -EIO &&
          s_bus.owner[ESPM_BUS_SPI][2] == 0);
    g_init_rc = 0;

    /* -- host 0 refused without claim; hosts 1/2 allowed -- */
    int before = g_init_calls;
    CHECK("host 0 -> -EPERM, no claim, driver untouched",
          wrap_spi_init(0, mosi, miso, sclk, 1000000, 0) == -EPERM &&
          s_bus.owner[ESPM_BUS_SPI][0] == 0 && g_init_calls == before);
    CHECK("transfer on host 0 -> -EPERM", wrap_spi_transfer(0, cs1, NULL, NULL, 4, 10) == -EPERM);
    CHECK("hosts 1 and 2 claimable",
          wrap_spi_init(1, mosi, miso, sclk, 1000000, 0) == 0 &&
          wrap_spi_init(2, mosi, miso, sclk, 1000000, 0) == 0);

    /* -- i2c cap: (int)(wlen+rlen) can no longer overflow -- */
    reset_registry();
    uint8_t buf[4] = {0};
    CHECK("i2c_xfer not held -> -EPERM",
          espm_hw_i2c_check_xfer(0, 0x50, buf, 1, buf, 1) == -EPERM);
    CHECK("claim i2c 0", espm_hw_gate_i2c(0, cs1, cs2) == 0);
    CHECK("i2c wlen=4096 accepted", espm_hw_i2c_check_xfer(0, 0x50, buf, ESPM_I2C_XFER_MAX, NULL, 0) == 0);
    CHECK("i2c wlen=4097 -> -EINVAL", espm_hw_i2c_check_xfer(0, 0x50, buf, ESPM_I2C_XFER_MAX + 1, NULL, 0) == -EINVAL);
    CHECK("i2c rlen=4097 -> -EINVAL", espm_hw_i2c_check_xfer(0, 0x50, NULL, 0, buf, ESPM_I2C_XFER_MAX + 1) == -EINVAL);
    CHECK("i2c wlen=rlen=0x7fffffff (sum overflows int) -> -EINVAL",
          espm_hw_i2c_check_xfer(0, 0x50, buf, 0x7fffffffu, buf, 0x7fffffffu) == -EINVAL);
    CHECK("i2c both zero / bad addr still -EINVAL",
          espm_hw_i2c_check_xfer(0, 0x50, NULL, 0, NULL, 0) == -EINVAL &&
          espm_hw_i2c_check_xfer(0, 0x80, buf, 1, NULL, 0) == -EINVAL);
}
