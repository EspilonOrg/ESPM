/* SPDX-License-Identifier: MIT */
/*
 * slave roles (I2C slave, SPI slave) and UART framing. The UARTX, I2CS
 * and SPIS blocks of src/espm_syscall.c (master wrappers of UART/I2C included,
 * since the role guard lives in them) are EXTRACTED between their *-CORE
 * markers by run.sh, not re-implemented, and compiled against the fake drivers
 * below (ESP-IDF API mirrored in stubs/slave_roles_stub.h). Ownership runs through the
 * REAL registry and the REAL espm_hwguard.h. The per-target expectations
 * (X_I2C_N, X_UART_N, X_SPI_PERIPH) come from run.sh, written independently of
 * espm_hwguard.h, so a wrong table turns the test red.
 *
 * The fakes are HARDENED, like those of the TWAI/RMT/1-Wire and DAC/PWM/PCNT tests: a queue handle that is not the
 * one the fake handed out (freed, zeroed, foreign) is counted in g_l4_misuse and
 * the call FAILS; i2c_slave_write_buffer on a port not installed as a slave fails;
 * an I2C slave install with both rings <= 100 bytes is refused as i2c.c:305 does;
 * spi_slave_queue_trans refuses a length that is not a multiple of 8 bits or over
 * max_transfer_sz; freeing a bounce buffer the "DMA" still owns is counted as a
 * use-after-free (g_uaf); the g_sem_bad counter of test_hw_guard.c catches a lock
 * handle wiped by a memset.
 *
 * NOT proven here, not verified on hardware: any real slave transaction (no external master
 * on the bench): the bit counter of the four chips, a master clocking BEFORE arm,
 * spi_slave_free with an armed DMA, the real loss rate of the I2C RX ring, what an
 * I2C master reads on TX underrun, real UART break/parity faults, the baud ceiling.
 * The I2C ring and the SPI/UART event sources below are MODELS of the IDF.
 */
#define ESPM_UART_LOCK_MS          300u
#define ESPM_UART_TEARDOWN_LOCK_MS 300u
#define ESPM_I2C_LOCK_MS           300u
#define ESPM_I2C_TEARDOWN_LOCK_MS  300u
#include "slave_roles_stub.h"
#if !defined(X_I2C_N) || !defined(X_UART_N) || !defined(X_SPI_PERIPH)
  #error "run.sh must pass the independent per-target expectations X_I2C_N X_UART_N X_SPI_PERIPH"
#endif

#define L4_MAGIC 0x14c0de14u
static int g_l4_misuse;

/* ── UART fake ── */
struct fq_t { unsigned magic; int ev[64]; int n, head; int late[8], late_n; };
static struct fq_t g_fq[8];
static int g_q_recv_n;
static int g_u_param_n, g_u_setpin_n, g_u_inst_n, g_u_read_n, g_u_brk_n, g_u_last_qsize;
static esp_err_t g_u_param_rc, g_u_setpin_rc, g_u_inst_rc, g_uart_del_rc;
static uart_config_t g_u_last_cfg;
static uint8_t g_u_brk_data[256]; static size_t g_u_brk_len; static int g_u_brk_bits;
static int g_u_brk_rc, g_u_brk_rc_set;
bool uart_is_driver_installed(uart_port_t p) { return g_uart_inst[p & 7]; }
esp_err_t uart_driver_delete(uart_port_t p)
{
    g_uart_del++;
    if (g_uart_del_rc != ESP_OK) return g_uart_del_rc;
    g_uart_inst[p & 7] = 0; memset(&g_fq[p & 7], 0, sizeof(g_fq[0]));   /* the driver frees its queue */
    return ESP_OK;
}
esp_err_t uart_param_config(uart_port_t p, const uart_config_t *c) { (void)p; g_u_param_n++; g_u_last_cfg = *c; return g_u_param_rc; }
esp_err_t uart_set_pin(uart_port_t p, int tx, int rx, int rts, int cts) { (void)p; (void)tx; (void)rx; (void)rts; (void)cts; g_u_setpin_n++; return g_u_setpin_rc; }
esp_err_t uart_driver_install(uart_port_t p, int rxbuf, int txbuf, int qsize, QueueHandle_t *q, int flags)
{
    (void)rxbuf; (void)txbuf; (void)flags;
    if (g_u_inst_rc != ESP_OK) return g_u_inst_rc;
    if (g_uart_inst[p & 7]) return ESP_ERR_INVALID_STATE;
    g_u_inst_n++; g_u_last_qsize = qsize; g_uart_inst[p & 7] = 1;
    if (q) *q = NULL;
    if (qsize > 0 && q) { memset(&g_fq[p & 7], 0, sizeof(g_fq[0])); g_fq[p & 7].magic = L4_MAGIC; *q = &g_fq[p & 7]; }
    return ESP_OK;
}
static int g_u_read_rc;
int uart_read_bytes(uart_port_t p, void *buf, uint32_t len, TickType_t t) { (void)p; (void)buf; (void)len; (void)t; g_u_read_n++; return g_u_read_rc; }
int uart_write_bytes_with_break(uart_port_t p, const void *src, size_t size, int brk)
{
    (void)p; g_u_brk_n++; memcpy(g_u_brk_data, src, size <= 256 ? size : 256); g_u_brk_len = size; g_u_brk_bits = brk;
    return g_u_brk_rc_set ? g_u_brk_rc : (int)size;
}
static void fq_push(int port, int type) { struct fq_t *f = &g_fq[port]; f->ev[f->n++] = type; }
static void fq_late(int port, int type) { struct fq_t *f = &g_fq[port]; f->late[f->late_n++] = type; }
static int fq_left(int port) { return g_fq[port].n - g_fq[port].head; }
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t t)
{
    struct fq_t *f = q;
    if (!f || f < g_fq || f >= g_fq + 8 || f->magic != L4_MAGIC) { g_l4_misuse++; return pdFALSE; }
    g_q_recv_n++;
    uart_event_t *ev = item;
    memset(ev, 0, sizeof(*ev));
    if (f->head < f->n) { ev->type = (uart_event_type_t)f->ev[f->head++]; return pdTRUE; }
    if (t > 0 && f->late_n) {              /* an event that arrives WHILE the caller waits */
        ev->type = (uart_event_type_t)f->late[0];
        memmove(f->late, f->late + 1, sizeof(int) * (size_t)--f->late_n);
        return pdTRUE;
    }
    return pdFALSE;
}

/* ── I2C fake ── */
#define L4_I2C_RING 256
static int g_i2_inst[8], g_i2_param_n, g_i2_inst_n, g_i2_cmd_begin_n, g_i2_tx_blocking, g_i2_rd_n, g_i2_wr_n;
static i2c_mode_t g_i2_mode[8];
static esp_err_t g_i2_param_rc, g_i2_inst_rc, g_i2_del_rc, g_i2_cmd_rc;
static i2c_config_t g_i2_last_cfg; static size_t g_i2_last_rx, g_i2_last_tx;
static uint8_t g_i2_tx[L4_I2C_RING + 64]; static int g_i2_tx_n, g_i2_tx_cap = L4_I2C_RING;
static uint8_t g_i2_rx[L4_I2C_RING]; static int g_i2_rx_n;
static int g_i2_wr_rc_set, g_i2_wr_rc, g_i2_rd_rc_set, g_i2_rd_rc;
esp_err_t i2c_driver_delete(i2c_port_t p)
{
    g_i2c_del++;
    if (!g_i2_inst[p & 7]) return ESP_ERR_INVALID_STATE;
    if (g_i2_del_rc != ESP_OK) return g_i2_del_rc;
    g_i2_inst[p & 7] = 0; g_i2_tx_n = g_i2_rx_n = 0;
    return ESP_OK;
}
esp_err_t i2c_param_config(i2c_port_t p, const i2c_config_t *c) { (void)p; g_i2_param_n++; g_i2_last_cfg = *c; return g_i2_param_rc; }
esp_err_t i2c_driver_install(i2c_port_t p, i2c_mode_t m, size_t rx, size_t tx, int flags)
{
    (void)flags;
    if (g_i2_inst_rc != ESP_OK) return g_i2_inst_rc;
    if (g_i2_inst[p & 7]) return ESP_ERR_INVALID_STATE;
    if (m == I2C_MODE_SLAVE && !(rx > 100 || tx > 100)) return ESP_ERR_INVALID_ARG;   /* i2c.c:305 */
    g_i2_inst_n++; g_i2_inst[p & 7] = 1; g_i2_mode[p & 7] = m; g_i2_last_rx = rx; g_i2_last_tx = tx;
    return ESP_OK;
}
i2c_cmd_handle_t i2c_cmd_link_create(void) { return &g_i2_param_n; }
void i2c_cmd_link_delete(i2c_cmd_handle_t c) { (void)c; }
esp_err_t i2c_master_start(i2c_cmd_handle_t c) { (void)c; return ESP_OK; }
esp_err_t i2c_master_stop(i2c_cmd_handle_t c) { (void)c; return ESP_OK; }
esp_err_t i2c_master_write_byte(i2c_cmd_handle_t c, uint8_t b, bool a) { (void)c; (void)b; (void)a; return ESP_OK; }
esp_err_t i2c_master_write(i2c_cmd_handle_t c, const uint8_t *d, size_t n, bool a) { (void)c; (void)d; (void)n; (void)a; return ESP_OK; }
esp_err_t i2c_master_read(i2c_cmd_handle_t c, uint8_t *d, size_t n, int a) { (void)c; (void)d; (void)n; (void)a; return ESP_OK; }
esp_err_t i2c_master_read_byte(i2c_cmd_handle_t c, uint8_t *d, int a) { (void)c; (void)d; (void)a; return ESP_OK; }
static TickType_t g_i2_last_ticks;
esp_err_t i2c_master_cmd_begin(i2c_port_t p, i2c_cmd_handle_t c, TickType_t t) { (void)p; (void)c; g_i2_last_ticks = t; g_i2_cmd_begin_n++; return g_i2_cmd_rc; }
int i2c_slave_write_buffer(i2c_port_t p, const uint8_t *d, int size, TickType_t t)
{
    g_i2_wr_n++;
    if (t != 0) g_i2_tx_blocking++;
    if (!g_i2_inst[p & 7] || g_i2_mode[p & 7] != I2C_MODE_SLAVE) return -1;
    if (g_i2_wr_rc_set) return g_i2_wr_rc;
    if (size < 0 || g_i2_tx_n + size > g_i2_tx_cap) return 0;       /* byte ring: all or nothing */
    memcpy(g_i2_tx + g_i2_tx_n, d, (size_t)size); g_i2_tx_n += size;
    return size;
}
int i2c_slave_read_buffer(i2c_port_t p, uint8_t *d, size_t max, TickType_t t)
{
    (void)t; g_i2_rd_n++;
    if (!g_i2_inst[p & 7] || g_i2_mode[p & 7] != I2C_MODE_SLAVE) return -1;
    if (g_i2_rd_rc_set) return g_i2_rd_rc;
    int n = g_i2_rx_n < (int)max ? g_i2_rx_n : (int)max;
    memcpy(d, g_i2_rx, (size_t)n); memmove(g_i2_rx, g_i2_rx + n, (size_t)(g_i2_rx_n - n)); g_i2_rx_n -= n;
    return n;
}

/* ── SPI slave fake ── */
static int g_sl_init_n, g_sl_free_n, g_sl_queue_n, g_sl_get_n, g_sl_bad;
static int g_sl_inst[8];
static esp_err_t g_sl_init_rc, g_sl_free_rc, g_sl_queue_rc;
static spi_bus_config_t g_sl_last_bus; static spi_slave_interface_config_t g_sl_last_cfg;
static spi_slave_transaction_t *g_sl_t;                  /* the transaction the "driver" holds */
static uint8_t g_sl_tx_seen[4200]; static size_t g_sl_tx_seen_n, g_sl_last_len_bits;
static uint8_t g_sl_frame[8000]; static long g_sl_frame_bits = -1;   /* what the external master clocks next */
static int g_sl_sat;                                     /* 1: the bit counter saturates at the armed length (hostile chip) */
static void (*g_sl_get_hook)(void);
esp_err_t spi_slave_initialize(spi_host_device_t h, const spi_bus_config_t *b, const spi_slave_interface_config_t *s, spi_dma_chan_t dma)
{
    (void)dma;
    g_sl_init_n++;
    if (g_sl_init_rc != ESP_OK) return g_sl_init_rc;
    if (h == 0 || h < 0 || h >= X_SPI_PERIPH) return ESP_ERR_INVALID_ARG;     /* host 0 = flash, host 2 absent on c3/c6 */
    if (g_sl_inst[h & 7]) return ESP_ERR_INVALID_STATE;
    g_sl_inst[h & 7] = 1; g_sl_last_bus = *b; g_sl_last_cfg = *s;
    return ESP_OK;
}
esp_err_t spi_slave_free(spi_host_device_t h)
{
    g_sl_free_n++;
    if (g_sl_free_rc != ESP_OK) return g_sl_free_rc;
    if (g_sl_t) { owned_del(g_sl_t->tx_buffer); owned_del(g_sl_t->rx_buffer); }   /* freeing the slave stops its DMA */
    g_sl_inst[h & 7] = 0; g_sl_t = NULL;
    return ESP_OK;
}
esp_err_t spi_slave_queue_trans(spi_host_device_t h, const spi_slave_transaction_t *t, TickType_t to)
{
    (void)to;
    g_sl_queue_n++;
    if (g_sl_queue_rc != ESP_OK) return g_sl_queue_rc;
    if (!g_sl_inst[h & 7]) return ESP_ERR_INVALID_STATE;
    if (g_sl_t) return ESP_ERR_TIMEOUT;                  /* queue_size 1 and one already in flight */
    if (t->length % 8 != 0 || t->length > (size_t)g_sl_last_bus.max_transfer_sz * 8) { g_sl_bad++; return ESP_ERR_INVALID_ARG; }
    g_sl_t = (spi_slave_transaction_t *)t;
    g_sl_last_len_bits = t->length;
    g_sl_tx_seen_n = t->length / 8 <= sizeof(g_sl_tx_seen) ? t->length / 8 : sizeof(g_sl_tx_seen);
    memcpy(g_sl_tx_seen, t->tx_buffer, g_sl_tx_seen_n);
    owned_add(t->tx_buffer); owned_add(t->rx_buffer);
    return ESP_OK;
}
esp_err_t spi_slave_get_trans_result(spi_host_device_t h, spi_slave_transaction_t **rt, TickType_t to)
{
    (void)to; (void)h;
    g_sl_get_n++;
    if (g_sl_get_hook) g_sl_get_hook();
    if (!g_sl_t || g_sl_frame_bits < 0) return ESP_ERR_TIMEOUT;           /* nothing clocked: stays armed */
    spi_slave_transaction_t *t = g_sl_t;
    size_t bits = (size_t)g_sl_frame_bits;
    t->trans_len = (g_sl_sat && bits > t->length) ? t->length : bits;      /* saturating counter on a hostile chip */
    size_t bytes = (bits + 7) / 8, room = t->length / 8;
    memcpy(t->rx_buffer, g_sl_frame, bytes < room ? bytes : room);          /* the DMA stops at the armed length */
    owned_del(t->tx_buffer); owned_del(t->rx_buffer);
    g_sl_t = NULL; g_sl_frame_bits = -1;
    *rt = t;
    return ESP_OK;
}
static void sl_frame(const void *d, size_t bytes, int extra_bits)
{
    memcpy(g_sl_frame, d, bytes); g_sl_frame[bytes] = 0xA0;           /* the partial byte, if any */
    g_sl_frame_bits = (long)(bytes * 8) + extra_bits;
}

/* the blocks under test (SPI-CORE was included by test_spi_review.h) */
#include SPIS_CORE_INC
#include UARTX_CORE_INC
#include I2CS_CORE_INC

/* ── harness ── */
static int P5;                 /* P1..P4 are the four usable pins of the TWAI/RMT/1-Wire tests; the slave roles need a fifth */
enum { F4_I2C, F4_SPI, F4_UART, F4_N };
static const int F4_TYPE[F4_N] = { ESPM_BUS_I2C, ESPM_BUS_SPI, ESPM_BUS_UART };
static const int F4_IDX[F4_N]  = { 0, 1, 1 };
static const char *F4_NAME[F4_N] = { "i2c", "spi", "uart" };

static void l4_reset(void)
{
    reset_registry();
    drv_reset();                     /* SPI master fakes + s_spi + owned list + locks (test_spi_review.h) */
    memset(s_spi_role, 0, sizeof(s_spi_role)); memset(s_spis, 0, sizeof(s_spis));
    memset(s_uart, 0, sizeof(s_uart)); memset(s_uart_pending, 0, sizeof(s_uart_pending));
    memset(s_i2c, 0, sizeof(s_i2c));
    uart_locks_init(); i2c_locks_init();
    for (int i = 0; i < ESPM_BUS_INDEX_MAX; i++) {          /* a previous test may leave one held */
        if (xSemaphoreTake(s_uart_lock[i], 0)) xSemaphoreGive(s_uart_lock[i]);
        if (xSemaphoreTake(s_i2c_lock[i], 0)) xSemaphoreGive(s_i2c_lock[i]);
    }
    memset(g_fq, 0, sizeof(g_fq)); g_q_recv_n = 0;
    g_u_param_n = g_u_setpin_n = g_u_inst_n = g_u_read_n = g_u_brk_n = g_u_last_qsize = 0;
    g_u_param_rc = g_u_setpin_rc = g_u_inst_rc = g_uart_del_rc = ESP_OK; g_u_read_rc = 0; g_u_brk_rc_set = 0;
    memset(g_uart_inst, 0, sizeof(g_uart_inst)); g_uart_del = 0;
    memset(g_i2_inst, 0, sizeof(g_i2_inst)); g_i2c_del = 0;
    g_i2_param_n = g_i2_inst_n = g_i2_cmd_begin_n = g_i2_tx_blocking = g_i2_rd_n = g_i2_wr_n = 0;
    g_i2_param_rc = g_i2_inst_rc = g_i2_del_rc = g_i2_cmd_rc = ESP_OK;
    g_i2_tx_n = g_i2_rx_n = 0; g_i2_tx_cap = L4_I2C_RING; g_i2_wr_rc_set = g_i2_rd_rc_set = 0;
    g_sl_init_n = g_sl_free_n = g_sl_queue_n = g_sl_get_n = g_sl_bad = 0;
    memset(g_sl_inst, 0, sizeof(g_sl_inst));
    g_sl_init_rc = g_sl_free_rc = g_sl_queue_rc = ESP_OK; g_sl_t = NULL; g_sl_frame_bits = -1; g_sl_sat = 0; g_sl_get_hook = NULL;
    g_free_hook = NULL; g_uaf = 0; memset(g_owned, 0, sizeof(g_owned));
    g_now_us = 0; g_now_step = 0;     /* the UART wait loop reads esp_timer_get_time */
    g_current = A;
}

static int slave_up(int f)
{
    switch (f) {
    case F4_I2C:  return wrap_i2c_slave_init(0, 0x42, P1, P2);
    case F4_SPI:  return wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    default:      return wrap_uart_init_ex(1, 115200, P1, P2, 8, 1, 1);
    }
}
static int master_up(int f)
{
    switch (f) {
    case F4_I2C:  return wrap_i2c_init(0, P1, P2, 100000);
    case F4_SPI:  return wrap_spi_init(1, P1, P2, P3, 1000000, 0);
    default:      return wrap_uart_init(1, 115200, P1, P2);
    }
}
/* peripheral CONFIGURATION calls made so far (the ones a role clash must never make) */
static int cfg_calls(int f)
{
    switch (f) {
    case F4_I2C:  return g_i2_param_n + g_i2_inst_n;
    case F4_SPI:  return g_init_calls + g_sl_init_n;
    default:      return g_u_param_n + g_u_inst_n + g_u_setpin_n;
    }
}
static int dels(int f)
{
    switch (f) {
    case F4_I2C:  return g_i2c_del;
    case F4_SPI:  return g_sl_free_n + g_free_calls;
    default:      return g_uart_del;
    }
}

/* ─ SLAVE-FORM ─ the 9 slots are where the contract put them, the constants are the contract's */
static void t4_form(void)
{
    printf("[slave-roles-form] slot order, constants, API version\n");
    CHECK("ESPM_API_VERSION is 2 (tunnel seal syscalls appended)", ESPM_API_VERSION == 2);
    CHECK("ESPM_UART_EVT_* values frozen 0..4, BREAK_DATA_MAX 256, I2C_SLAVE_BUF 256",
          ESPM_UART_EVT_NONE == 0 && ESPM_UART_EVT_BREAK == 1 && ESPM_UART_EVT_PARITY_ERR == 2 &&
          ESPM_UART_EVT_FRAME_ERR == 3 && ESPM_UART_EVT_OVERFLOW == 4 &&
          ESPM_UART_BREAK_DATA_MAX == 256 && ESPM_I2C_SLAVE_BUF == 256);
    CHECK("ESPM_ROLE_MASTER == 0 (also 'plain UART'), ESPM_ROLE_SLAVE == 1", ESPM_ROLE_MASTER == 0 && ESPM_ROLE_SLAVE == 1);
    size_t o = offsetof(espm_sys_t, onewire_search_rom) + sizeof(void *);
    CHECK("the 9 slave-role slots are contiguous, in contract order, between onewire_search_rom and dac_init",
          offsetof(espm_sys_t, i2c_slave_init) == o &&
          offsetof(espm_sys_t, i2c_slave_set_response) == o + 1 * sizeof(void *) &&
          offsetof(espm_sys_t, i2c_slave_poll_write)   == o + 2 * sizeof(void *) &&
          offsetof(espm_sys_t, spi_slave_init)         == o + 3 * sizeof(void *) &&
          offsetof(espm_sys_t, spi_slave_arm)          == o + 4 * sizeof(void *) &&
          offsetof(espm_sys_t, spi_slave_poll_result)  == o + 5 * sizeof(void *) &&
          offsetof(espm_sys_t, uart_init_ex)           == o + 6 * sizeof(void *) &&
          offsetof(espm_sys_t, uart_send_break)        == o + 7 * sizeof(void *) &&
          offsetof(espm_sys_t, uart_poll_event)        == o + 8 * sizeof(void *) &&
          offsetof(espm_sys_t, dac_init)               == o + 9 * sizeof(void *));
    /* the wrappers have the exact slot signatures (assignment to the slot type = compile-time proof) */
    espm_sys_t *sys = NULL; (void)sys;
    int (*a1)(int, uint8_t, int, int) = wrap_i2c_slave_init;
    int (*a2)(int, const void *, size_t) = wrap_i2c_slave_set_response;
    int (*a3)(int, void *, size_t, uint32_t) = wrap_i2c_slave_poll_write;
    int (*a4)(int, int, int, int, int, uint8_t) = wrap_spi_slave_init;
    int (*a5)(int, const void *, size_t, size_t) = wrap_spi_slave_arm;
    int (*a6)(int, void *, size_t, size_t *, uint32_t) = wrap_spi_slave_poll_result;
    int (*a7)(int, uint32_t, int, int, uint8_t, uint8_t, uint8_t) = wrap_uart_init_ex;
    int (*a8)(int, const void *, size_t, int) = wrap_uart_send_break;
    int (*a9)(int, uint8_t *, uint32_t) = wrap_uart_poll_event;
    CHECK("wrappers assignable to the 9 slot types", a1 && a2 && a3 && a4 && a5 && a6 && a7 && a8 && a9);
}

/* ─ SLAVE-PINS ─ per target */
static void t4_pins(void)
{
    printf("[l4-pins] pin filter and port ranges, target %s\n", TARGET_NAME);
    bool fresh;
    int bad = 0, nforbid = 0;
    const int pool[5] = { P1, P2, P3, P4, P5 };
    for (int p = 0; p < GPIO_NUM_MAX; p++) {
        bool forbidden = false;
        for (int k = 0; k < (int)(sizeof(FORBIDDEN) / sizeof(FORBIDDEN[0])); k++) if (FORBIDDEN[k] == p) forbidden = true;
        int q[3], nq = 0;                                       /* three usable pins different from p */
        for (int k = 0; k < 5 && nq < 3; k++) if (pool[k] != p) q[nq++] = pool[k];
        l4_reset();
        int ri = espm_hw_gate_i2c_slave_x(0, 0x42, p, q[0], &fresh);
        l4_reset();
        int rs = espm_hw_gate_spi_slave_x(1, q[0], q[1], q[2], p, 0, &fresh);       /* p as CS */
        l4_reset();
        int ru = espm_hw_gate_uart_ex_x(1, 115200, p, -1, 8, 0, 1, &fresh);
        if (forbidden) {
            nforbid++;
            if (ri != -EPERM) { bad++; printf("    i2c slave pin %d not refused (%d)\n", p, ri); }
            if (ru != -EPERM) { bad++; printf("    uart_ex pin %d not refused (%d)\n", p, ru); }
            if (rs != -EPERM) { bad++; printf("    spi slave CS pin %d not refused (%d)\n", p, rs); }
        } else if (ri != 0 || ru != 0 || rs != 0) {
            bad++; printf("    pin %d wrongly refused (%d,%d,%d)\n", p, ri, rs, ru);
        }
    }
    l4_reset();
    CHECK("every forbidden pin refused by i2c_slave_init / uart_init_ex / spi_slave_init (EPERM), every other pin accepted", bad == 0 && nforbid > 0);
    int bad_pin = FORBIDDEN[0];
    l4_reset();
    CHECK("spi_slave_init: forbidden CS alone -> -EPERM, no claim",
          espm_hw_gate_spi_slave_x(1, P1, P2, P3, bad_pin, 0, &fresh) == -EPERM && s_bus.owner[ESPM_BUS_SPI][1] == 0);
    CHECK("spi_slave_init: forbidden SCLK -> -EPERM", espm_hw_gate_spi_slave_x(1, P1, P2, bad_pin, P4, 0, &fresh) == -EPERM);
    CHECK("spi_slave_init: forbidden MOSI -> -EPERM", espm_hw_gate_spi_slave_x(1, bad_pin, P2, P3, P4, 0, &fresh) == -EPERM);
    CHECK("pin -1 refused -EINVAL everywhere on i2c/spi slave (no 'keep the pin')",
          espm_hw_gate_i2c_slave_x(0, 0x42, -1, P2, &fresh) == -EINVAL &&
          espm_hw_gate_i2c_slave_x(0, 0x42, P1, -1, &fresh) == -EINVAL &&
          espm_hw_gate_spi_slave_x(1, -1, P2, P3, P4, 0, &fresh) == -EINVAL &&
          espm_hw_gate_spi_slave_x(1, P1, -1, P3, P4, 0, &fresh) == -EINVAL &&
          espm_hw_gate_spi_slave_x(1, P1, P2, -1, P4, 0, &fresh) == -EINVAL &&
          espm_hw_gate_spi_slave_x(1, P1, P2, P3, -1, 0, &fresh) == -EINVAL && s_bus.owner[ESPM_BUS_SPI][1] == 0);
    CHECK("uart_init_ex keeps the uart rule: pin -1 means 'do not touch', accepted",
          espm_hw_gate_uart_ex_x(1, 115200, -1, -1, 8, 0, 1, &fresh) == 0);
    l4_reset();
    CHECK("spi_slave_init: two equal pins -> -EINVAL (all 6 pairs)",
          espm_hw_gate_spi_slave_x(1, P1, P1, P3, P4, 0, &fresh) == -EINVAL && espm_hw_gate_spi_slave_x(1, P1, P2, P1, P4, 0, &fresh) == -EINVAL &&
          espm_hw_gate_spi_slave_x(1, P1, P2, P3, P1, 0, &fresh) == -EINVAL && espm_hw_gate_spi_slave_x(1, P1, P2, P2, P4, 0, &fresh) == -EINVAL &&
          espm_hw_gate_spi_slave_x(1, P1, P2, P3, P2, 0, &fresh) == -EINVAL && espm_hw_gate_spi_slave_x(1, P1, P2, P3, P3, 0, &fresh) == -EINVAL);
    CHECK("i2c_slave_init: sda == scl -> -EINVAL", espm_hw_gate_i2c_slave_x(0, 0x42, P1, P1, &fresh) == -EINVAL);
    CHECK("spi_slave_init: mode 4 -> -EINVAL", espm_hw_gate_spi_slave_x(1, P1, P2, P3, P4, 4, &fresh) == -EINVAL);
    CHECK("spi_slave_init: host 0 (flash bus) -> -EPERM, nothing claimed",
          espm_hw_gate_spi_slave_x(0, P1, P2, P3, P4, 0, &fresh) == -EPERM && s_bus.owner[ESPM_BUS_SPI][0] == 0);
    CHECK("spi_slave_init: host out of the table -> -EINVAL", espm_hw_gate_spi_slave_x(ESPM_BUS_INDEX_MAX, P1, P2, P3, P4, 0, &fresh) == -EINVAL);
#if CONFIG_IDF_TARGET_ESP32
    CHECK("esp32: i2c_slave_init(0,0x42,6,7) -> -EPERM (flash pins)", espm_hw_gate_i2c_slave_x(0, 0x42, 6, 7, &fresh) == -EPERM);
    CHECK("esp32: spi_slave_init miso=34 (input only) -> -EINVAL, no claim",
          espm_hw_gate_spi_slave_x(1, P1, 34, P3, P4, 0, &fresh) == -EINVAL && s_bus.owner[ESPM_BUS_SPI][1] == 0);
#endif
    CHECK("i2c port == X_I2C_N (first one the chip lacks) -> -EINVAL, last valid port accepted",
          espm_hw_gate_i2c_slave_x(X_I2C_N, 0x42, P1, P2, &fresh) == -EINVAL && espm_hw_gate_i2c_slave_x(X_I2C_N - 1, 0x42, P1, P2, &fresh) == 0);
    l4_reset();
    CHECK("uart port == X_UART_N -> -EINVAL (the C6 LP uart included), last valid port accepted",
          espm_hw_gate_uart_ex_x(X_UART_N, 115200, P1, P2, 8, 0, 1, &fresh) == -EINVAL &&
          espm_hw_gate_uart_ex_x(X_UART_N - 1, 115200, P1, P2, 8, 0, 1, &fresh) == 0);
    l4_reset();
    CHECK("console UART refused -EPERM by uart_init_ex, no claim",
          espm_hw_gate_uart_ex_x(ESPM_CONSOLE_UART_NUM, 115200, P1, P2, 8, 0, 1, &fresh) == -EPERM && s_bus.owner[ESPM_BUS_UART][ESPM_CONSOLE_UART_NUM] == 0 && !fresh);
    /* the host the CHIP lacks is refused by the driver (fake models SPI3 absence from X_SPI_PERIPH) */
    l4_reset();
    int rc = wrap_spi_slave_init(2, P1, P2, P3, P4, 0);
    CHECK("spi_slave_init host 2: present (esp32/s3) -> 0, absent (c3/c6) -> -EINVAL and the claim is given back",
          X_SPI_PERIPH == 3 ? rc == 0 : (rc == -EINVAL && s_bus.owner[ESPM_BUS_SPI][2] == 0));
}

/* ─ SLAVE-ERRNO ─ I2C */
static void t4_errno_i2c(void)
{
    printf("[l4-errno-i2c] every return code of i2c_slave_*\n");
    uint8_t buf[300], out[300];
    for (int i = 0; i < 300; i++) buf[i] = (uint8_t)i;
    l4_reset();
    CHECK("addr7 0 -> -EINVAL", wrap_i2c_slave_init(0, 0x00, P1, P2) == -EINVAL);
    CHECK("addr7 0x80 -> -EINVAL", wrap_i2c_slave_init(0, 0x80, P1, P2) == -EINVAL);
    CHECK("addr7 0x01 accepted (reserved addresses are not the ABI's police)", wrap_i2c_slave_init(0, 0x01, P1, P2) == 0 && g_i2_last_cfg.slave.slave_addr == 0x01);
    l4_reset();
    CHECK("addr7 0x7F accepted", wrap_i2c_slave_init(0, 0x7F, P1, P2) == 0 && g_i2_last_cfg.slave.slave_addr == 0x7F);
    l4_reset();
    CHECK("slave init: ok -> 0, driver installed SLAVE with 256+256 byte rings, 7-bit addr, 400k",
          wrap_i2c_slave_init(0, 0x42, P1, P2) == 0 && g_i2_last_cfg.mode == I2C_MODE_SLAVE &&
          g_i2_last_cfg.slave.slave_addr == 0x42 && g_i2_last_cfg.slave.addr_10bit_en == 0 &&
          g_i2_last_cfg.slave.maximum_speed == 400000 && g_i2_last_rx == 256 && g_i2_last_tx == 256 &&
          g_i2_last_cfg.sda_io_num == P1 && g_i2_last_cfg.scl_io_num == P2 && s_i2c[0].role == ESPM_ROLE_SLAVE);
    l4_reset(); g_i2_inst_rc = ESP_ERR_INVALID_STATE;
    CHECK("install INVALID_STATE on a FREE bus (a driver nobody here knows) -> -EBUSY, claim given back",
          wrap_i2c_slave_init(0, 0x42, P1, P2) == -EBUSY && s_bus.owner[ESPM_BUS_I2C][0] == 0 && !s_i2c[0].up);
    l4_reset(); g_i2_inst_rc = ESP_ERR_NO_MEM;
    CHECK("install NO_MEM -> -ENOMEM, claim given back", wrap_i2c_slave_init(0, 0x42, P1, P2) == -ENOMEM && s_bus.owner[ESPM_BUS_I2C][0] == 0);
    l4_reset(); g_i2_param_rc = ESP_ERR_INVALID_ARG;
    CHECK("param_config INVALID_ARG -> -EINVAL", wrap_i2c_slave_init(0, 0x42, P1, P2) == -EINVAL && s_bus.owner[ESPM_BUS_I2C][0] == 0);
    l4_reset(); g_i2_inst_rc = ESP_FAIL;
    CHECK("any other driver failure -> -EIO (never -1)", wrap_i2c_slave_init(0, 0x42, P1, P2) == -EIO && wrap_i2c_slave_init(0, 0x42, P1, P2) == -EIO);
    l4_reset();
    wrap_i2c_slave_init(0, 0x42, P1, P2);
    g_current = B;
    CHECK("held by another module -> -EBUSY", wrap_i2c_slave_init(0, 0x42, P1, P2) == -EBUSY);
    g_current = A;
    /* set_response */
    l4_reset();
    CHECK("set_response without a claim -> -EPERM", wrap_i2c_slave_set_response(0, buf, 4) == -EPERM);
    wrap_i2c_slave_init(0, 0x42, P1, P2);
    CHECK("set_response: data NULL -> -EINVAL", wrap_i2c_slave_set_response(0, NULL, 4) == -EINVAL);
    CHECK("set_response: len 0 -> -EINVAL", wrap_i2c_slave_set_response(0, buf, 0) == -EINVAL);
    CHECK("set_response: len 257 -> -EINVAL, nothing queued", wrap_i2c_slave_set_response(0, buf, 257) == -EINVAL && g_i2_tx_n == 0 && g_i2_wr_n == 0);
    CHECK("set_response: len 256 -> 256 queued", wrap_i2c_slave_set_response(0, buf, 256) == 256 && g_i2_tx_n == 256 && memcmp(g_i2_tx, buf, 256) == 0);
    CHECK("set_response is called with 0 ticks (never blocks on the ring)", g_i2_tx_blocking == 0);
    l4_reset(); wrap_i2c_slave_init(0, 0x42, P1, P2);
    CHECK("set_response APPENDS (two calls, two chunks in order)",
          wrap_i2c_slave_set_response(0, buf, 3) == 3 && wrap_i2c_slave_set_response(0, buf + 10, 2) == 2 &&
          g_i2_tx_n == 5 && g_i2_tx[0] == 0 && g_i2_tx[3] == 10 && g_i2_tx[4] == 11);
    l4_reset(); wrap_i2c_slave_init(0, 0x42, P1, P2);
    CHECK("SLAVE-I2C-CAP: 200 queued, then 100 more: no room -> -EAGAIN AND 0 byte added (all or nothing)",
          wrap_i2c_slave_set_response(0, buf, 200) == 200 && wrap_i2c_slave_set_response(0, buf, 100) == -EAGAIN && g_i2_tx_n == 200);
    CHECK("... a smaller one that fits still goes in", wrap_i2c_slave_set_response(0, buf, 56) == 56 && g_i2_tx_n == 256);
    g_i2_wr_rc_set = 1; g_i2_wr_rc = -1;
    CHECK("driver error (-1) -> -EIO, never -1", wrap_i2c_slave_set_response(0, buf, 1) == -EIO);
    g_i2_wr_rc_set = 1; g_i2_wr_rc = 0;
    CHECK("driver answered 0 (TX mutex not obtained) -> -EAGAIN", wrap_i2c_slave_set_response(0, buf, 1) == -EAGAIN);
    /* SLAVE-I2C-PARTIAL (mutation pass): the fake ring is all-or-nothing, so no test ever fed the wrapper a
     * PARTIAL count (0 < n < len). A wrapper that counted any n > 0 as "queued" passed every check. */
    g_i2_wr_rc_set = 1; g_i2_wr_rc = 3;
    CHECK("SLAVE-I2C-PARTIAL: driver says 3 of 4 bytes queued -> -EAGAIN (neither 4 nor 3: a partial is never reported complete)",
          wrap_i2c_slave_set_response(0, buf, 4) == -EAGAIN);
    g_i2_wr_rc_set = 1; g_i2_wr_rc = 1;
    CHECK("... 1 of 256 -> -EAGAIN too", wrap_i2c_slave_set_response(0, buf, 256) == -EAGAIN);
    g_i2_wr_rc_set = 0;
    /* poll_write */
    l4_reset();
    CHECK("poll_write without a claim -> -EPERM", wrap_i2c_slave_poll_write(0, out, 8, 0) == -EPERM);
    wrap_i2c_slave_init(0, 0x42, P1, P2);
    CHECK("poll_write: buf NULL -> -EINVAL", wrap_i2c_slave_poll_write(0, NULL, 8, 0) == -EINVAL);
    CHECK("poll_write: max 0 -> -EINVAL", wrap_i2c_slave_poll_write(0, out, 0, 0) == -EINVAL);
    CHECK("poll_write: max 257 -> -EINVAL", wrap_i2c_slave_poll_write(0, out, 257, 0) == -EINVAL);
    CHECK("poll_write: timeout 5001 -> -EINVAL (never clamped)", wrap_i2c_slave_poll_write(0, out, 8, 5001) == -EINVAL);
    CHECK("poll_write: no byte -> -ETIMEDOUT, not 0", wrap_i2c_slave_poll_write(0, out, 8, 10) == -ETIMEDOUT);
    memcpy(g_i2_rx, buf, 5); g_i2_rx_n = 5;
    memset(out, 0xEE, sizeof(out));
    CHECK("poll_write: 5 bytes pending, max 8 -> 5 and the bytes are the master's, tail untouched",
          wrap_i2c_slave_poll_write(0, out, 8, 10) == 5 && memcmp(out, buf, 5) == 0 && out[5] == 0xEE);
    memcpy(g_i2_rx, buf, 20); g_i2_rx_n = 20;
    CHECK("poll_write: more pending than max -> exactly max (== max means 'maybe more'), rest kept",
          wrap_i2c_slave_poll_write(0, out, 8, 10) == 8 && g_i2_rx_n == 12);
    g_i2_rd_rc_set = 1; g_i2_rd_rc = -1;
    CHECK("driver read error (-1) -> -EIO", wrap_i2c_slave_poll_write(0, out, 8, 10) == -EIO);
    g_i2_rd_rc_set = 0;
    /* D-I2C-1: a full RX ring loses the NEWEST bytes with no signal: the wrapper cannot see it, so it never says -EOVERFLOW */
    g_i2_rx_n = 0; memcpy(g_i2_rx, buf, 256); g_i2_rx_n = 256;
    { int rcv = wrap_i2c_slave_poll_write(0, out, 256, 10);
      CHECK("a completely full RX ring reads as a plain 256 (never -EOVERFLOW: the driver gives no signal to promise it)", rcv == 256); }
    /* wrong role */
    l4_reset(); wrap_i2c_init(0, P1, P2, 100000);
    CHECK("set_response on a MASTER port -> -ENOTSUP, driver untouched", wrap_i2c_slave_set_response(0, buf, 4) == -ENOTSUP && g_i2_wr_n == 0);
    CHECK("poll_write on a MASTER port -> -ENOTSUP, driver untouched", wrap_i2c_slave_poll_write(0, out, 8, 0) == -ENOTSUP && g_i2_rd_n == 0);
}

/* The mode the generic init test uses: classic refuses CPHA=1, so it is exercised with 2 there. */
#if CONFIG_IDF_TARGET_ESP32
#define SPIS_TEST_MODE 2
#else
#define SPIS_TEST_MODE 3
#endif

/* What an external master reads on MISO. Measured on classic silicon: the slave
 * launches one bit early, so the master's n-bit window is bits [1 .. n] of the
 * stream the DMA emits (MSB first inside each byte), NOT bits [0 .. n-1]. */
static void spis_master_read(const uint8_t *stream, size_t nbytes, uint8_t *out)
{
    for (size_t b = 0; b < nbytes * 8; b++) {
        size_t sb = b + 1;
        unsigned bit = (stream[sb / 8] >> (7 - sb % 8)) & 1u;
        if (bit) out[b / 8] |= (uint8_t)(0x80u >> (b % 8)); else out[b / 8] &= (uint8_t)~(0x80u >> (b % 8));
    }
}

/* The master-visible stream is tx[0..n) then 1s, over `armed` bytes (classic: the DMA stream
 * is that, one bit later and read from bit 1; elsewhere it is that, as is). */
static bool spis_bounce_is(const uint8_t *tx, size_t n, size_t armed)
{
    uint8_t got[4200] = {0};
    size_t win = armed - 1;
#if CONFIG_IDF_TARGET_ESP32
    spis_master_read(g_sl_tx_seen, win, got);
#else
    memcpy(got, g_sl_tx_seen, win);
#endif
    if (memcmp(got, tx, n) != 0) return false;
    for (size_t i = n; i < win; i++) if (got[i] != 0xFF) return false;
    return true;
}

/* ─ SLAVE-SPI-MISO ─ the 1-bit early launch of the classic slave ─ */
static void t4_spi_miso(void)
{
    printf("[l4-spi-miso] master reads exactly what the module armed (target %s)\n", TARGET_NAME);
    static const uint8_t vec[][4] = {
        {0xca,0xfe,0xba,0xbe}, {0x00,0x00,0x00,0x00}, {0x12,0x34,0x56,0x78},   /* even LSB */
        {0xde,0xad,0xbe,0xef}, {0xff,0xff,0xff,0xff}, {0x80,0x00,0x00,0x01} }; /* odd LSB */
    static const size_t lens[] = {1, 4, 5, 4096};
    int bad_words = 0, bad_pad = 0, bad_len = 0, n = 0;
    static uint8_t big[4096], got[4096 + 8];
    for (size_t v = 0; v < sizeof(vec) / sizeof(vec[0]); v++) {
        for (size_t li = 0; li < sizeof(lens) / sizeof(lens[0]); li++) {
            size_t len = lens[li];
            for (size_t i = 0; i < len; i++) big[i] = vec[v][i % 4];
            l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
            int rc = wrap_spi_slave_arm(1, big, len, len);
            size_t armed = ((len + 3u) & ~(size_t)3u) + 4u;
            if (rc != 0 || g_sl_last_len_bits != armed * 8u) { bad_len++; continue; }
            memset(got, 0, sizeof(got));
            spis_master_read(g_sl_tx_seen, armed - 1, got);       /* a master clocking all but the last bit */
#if CONFIG_IDF_TARGET_ESP32
            /* classic: the master window starts at stream bit 1 and shows tx, then 1s */
            if (memcmp(got, big, len) != 0) bad_words++;
            for (size_t i = len; i < armed - 1; i++) if (got[i] != 0xFF) bad_pad++;
#else
            /* every other chip: the stream is tx || 0xFF.. byte for byte, no shift */
            if (memcmp(g_sl_tx_seen, big, len) != 0) bad_words++;
            for (size_t i = len; i < armed; i++) if (g_sl_tx_seen[i] != 0xFF) bad_pad++;
#endif
            n++;
        }
    }
    CHECK("24 cases (6 patterns x tx_len 1/4/5/4096) armed, length unchanged", n == 24 && bad_len == 0);
    CHECK("master reads EXACTLY the armed bytes (even AND odd LSB), identity stream off classic", bad_words == 0);
    CHECK("padding after tx stays 1s (a master clocking past tx_len still sees the sentinel)", bad_pad == 0);

    /* the pure helper, whatever the target */
    uint8_t b[8] = {0xde,0xad,0xbe,0xef,0xff,0xff,0xff,0xff}, r[4] = {0};
    spis_shift_tx_right1(b, 8);
    spis_master_read(b, 4, r);
    CHECK("helper: deadbeef -> master window deadbeef", memcmp(r, "\xde\xad\xbe\xef", 4) == 0);
    uint8_t c[8] = {0xca,0xfe,0xba,0xbe,0xff,0xff,0xff,0xff};
    spis_shift_tx_right1(c, 8);
    CHECK("helper: cafebabe (even LSB) -> stream starts with a dummy 1 bit, x0 moved into byte 4",
          c[0] == 0xe5 && c[3] == 0x5f && c[4] == 0x7f);
    spis_master_read(c, 4, r);
    CHECK("helper: cafebabe -> master window cafebabe (NOT cafebabf)", memcmp(r, "\xca\xfe\xba\xbe", 4) == 0);
    uint8_t z[4] = {0, 0, 0, 0xff};
    spis_shift_tx_right1(z, 4);
    CHECK("helper: the bit shifted out of the last byte is dropped, zero-length is safe",
          z[0] == 0x80 && z[3] == 0x7f && (spis_shift_tx_right1(z, 0), z[0] == 0x80));

    /* CPHA=1 */
    l4_reset();
#if CONFIG_IDF_TARGET_ESP32
    CHECK("classic: mode 1 and 3 -> -ENOTSUP, driver never initialised, claim given back",
          wrap_spi_slave_init(1, P1, P2, P3, P4, 1) == -ENOTSUP && wrap_spi_slave_init(1, P1, P2, P3, P4, 3) == -ENOTSUP &&
          g_sl_init_n == 0 && s_bus.owner[ESPM_BUS_SPI][1] == 0 && s_spi_role[1] == ESPM_ROLE_MASTER);
    CHECK("classic: mode 0 and 2 accepted", wrap_spi_slave_init(1, P1, P2, P3, P4, 0) == 0 && (spi_slave_teardown(1), l4_reset(), 1) &&
          wrap_spi_slave_init(1, P1, P2, P3, P4, 2) == 0);
#else
    CHECK("other chips: modes 1 and 3 stay accepted", wrap_spi_slave_init(1, P1, P2, P3, P4, 1) == 0 && (spi_slave_teardown(1), l4_reset(), 1) &&
          wrap_spi_slave_init(1, P1, P2, P3, P4, 3) == 0);
#endif
}

/* ─ SLAVE-ERRNO ─ SPI */
static void t4_errno_spi(void)
{
    printf("[l4-errno-spi] every return code of spi_slave_*\n");
    uint8_t tx[16], rx[16];
    for (int i = 0; i < 16; i++) tx[i] = (uint8_t)(0x10 + i);
    size_t olen = 77;
    l4_reset();
    CHECK("slave init ok -> 0; bus max_transfer_sz = 4096 + 4 (sentinel word), queue_size 1, CS and mode passed, DMA auto",
          wrap_spi_slave_init(1, P1, P2, P3, P4, SPIS_TEST_MODE) == 0 && g_sl_last_bus.max_transfer_sz == 4100 && g_sl_last_cfg.queue_size == 1 &&
          g_sl_last_cfg.spics_io_num == P4 && g_sl_last_cfg.mode == SPIS_TEST_MODE && g_sl_last_bus.mosi_io_num == P1 &&
          g_sl_last_bus.miso_io_num == P2 && g_sl_last_bus.sclk_io_num == P3 && s_spi_role[1] == ESPM_ROLE_SLAVE);
    l4_reset(); g_sl_init_rc = ESP_ERR_INVALID_STATE;
    CHECK("host already taken inside the firmware (INVALID_STATE) -> -EBUSY, claim given back",
          wrap_spi_slave_init(1, P1, P2, P3, P4, 0) == -EBUSY && s_bus.owner[ESPM_BUS_SPI][1] == 0 && s_spi_role[1] == ESPM_ROLE_MASTER);
    l4_reset(); g_sl_init_rc = ESP_ERR_NO_MEM;
    CHECK("NO_MEM -> -ENOMEM", wrap_spi_slave_init(1, P1, P2, P3, P4, 0) == -ENOMEM);
    l4_reset(); g_sl_init_rc = ESP_FAIL;
    CHECK("other failure -> -EIO", wrap_spi_slave_init(1, P1, P2, P3, P4, 0) == -EIO);
    l4_reset();
    CHECK("arm without a claim -> -EPERM", wrap_spi_slave_arm(1, tx, 4, 4) == -EPERM);
    CHECK("poll_result without a claim -> -EPERM", wrap_spi_slave_poll_result(1, rx, 4, &olen, 0) == -EPERM && olen == 77);
    wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    CHECK("arm: tx_len 0 and rx_capacity 0 -> -EINVAL", wrap_spi_slave_arm(1, tx, 0, 0) == -EINVAL);
    CHECK("arm: tx NULL with tx_len > 0 -> -EINVAL", wrap_spi_slave_arm(1, NULL, 4, 4) == -EINVAL);
    CHECK("arm: capacity 4097 (rx) -> -EINVAL, nothing queued", wrap_spi_slave_arm(1, tx, 4, 4097) == -EINVAL && g_sl_queue_n == 0);
    CHECK("arm: tx_len 4097 -> -EINVAL", wrap_spi_slave_arm(1, tx, 4097, 0) == -EINVAL && g_sl_queue_n == 0);
    CHECK("poll_result before arm -> -ENOENT, *out_len untouched", wrap_spi_slave_poll_result(1, rx, 4, &olen, 0) == -ENOENT && olen == 77 && g_sl_get_n == 0);
    CHECK("poll_result: out_len NULL -> -EINVAL", wrap_spi_slave_poll_result(1, rx, 4, NULL, 0) == -EINVAL);
    CHECK("poll_result: timeout 5001 -> -EINVAL", wrap_spi_slave_poll_result(1, rx, 4, &olen, 5001) == -EINVAL);
    CHECK("arm 8/8 -> 0, exactly ONE transaction in the driver, armed length 12 bytes (cap 8 + sentinel word)",
          wrap_spi_slave_arm(1, tx, 8, 8) == 0 && g_sl_queue_n == 1 && g_sl_last_len_bits == 96 && g_sl_bad == 0);
    CHECK("TX bounce: the module's 8 bytes, then 0xFF through the sentinel word (as the MASTER reads it on classic)",
          spis_bounce_is(tx, 8, 12) && g_sl_tx_seen_n == 12);
    CHECK("arm again before poll_result -> -EBUSY (no queue), still one transaction", wrap_spi_slave_arm(1, tx, 4, 4) == -EBUSY && g_sl_queue_n == 1);
    CHECK("the armed transaction owns its buffers (DMA), none freed yet", g_uaf == 0 && g_owned[0] && g_owned[1]);
    CHECK("poll_result with the master silent -> -ETIMEDOUT, transaction STAYS armed, *out_len untouched",
          wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == -ETIMEDOUT && olen == 77 && wrap_spi_slave_arm(1, tx, 4, 4) == -EBUSY);
    CHECK("poll_result: rx_max < rx_capacity -> -EINVAL and NOTHING consumed (still armed, no driver wait)",
          (g_sl_get_n = 0, wrap_spi_slave_poll_result(1, rx, 7, &olen, 0) == -EINVAL) && g_sl_get_n == 0 && wrap_spi_slave_arm(1, tx, 4, 4) == -EBUSY);
    CHECK("poll_result: rx_buf NULL with rx_capacity > 0 -> -EINVAL, nothing consumed",
          wrap_spi_slave_poll_result(1, NULL, 8, &olen, 0) == -EINVAL && g_sl_get_n == 0);
    sl_frame(tx, 8, 0);
    CHECK("then a correct poll_result consumes it: 0, out_len 8, rx == what the master clocked",
          wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == 0 && olen == 8 && memcmp(rx, tx, 8) == 0);
    CHECK("slot freed, bounce freed (no leak, no UAF): a new arm works", g_uaf == 0 && wrap_spi_slave_arm(1, tx, 4, 4) == 0);
    CHECK("poll_result after consumption of the previous one waits on the new one -> -ETIMEDOUT", wrap_spi_slave_poll_result(1, rx, 4, &olen, 0) == -ETIMEDOUT);
    /* tx only, rx only */
    l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    CHECK("tx-only arm (rx_capacity 0) accepted, poll_result with rx_buf NULL and rx_max 0 accepted",
          wrap_spi_slave_arm(1, tx, 5, 0) == 0 && g_sl_last_len_bits == 8 * 12 && (sl_frame(tx, 5, 0), wrap_spi_slave_poll_result(1, NULL, 0, &olen, 5) == 0) && olen == 5);
    l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    CHECK("rx-only arm (tx NULL, tx_len 0): TX bounce is all 0xFF, rx_capacity 6 -> armed 8+4",
          wrap_spi_slave_arm(1, NULL, 0, 6) == 0 && g_sl_last_len_bits == 8 * 12 && g_sl_tx_seen[0] == 0xFF && g_sl_tx_seen[11] == 0xFF);
    l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    CHECK("capacity 4096 -> armed 4100 bytes (= max_transfer_sz), the driver accepts it",
          wrap_spi_slave_arm(1, NULL, 0, 4096) == 0 && g_sl_last_len_bits == 4100 * 8 && g_sl_bad == 0);
    /* driver failures */
    l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0); g_sl_queue_rc = ESP_FAIL;
    CHECK("queue_trans failure -> -EIO, bounce freed (never queued), slot stays free",
          wrap_spi_slave_arm(1, tx, 4, 4) == -EIO && s_spis[1].phase == ESPM_SPIS_IDLE && g_uaf == 0);
    g_sl_queue_rc = ESP_OK;
    CHECK("... and a retry then works", wrap_spi_slave_arm(1, tx, 4, 4) == 0);
    /* wrong role */
    l4_reset(); wrap_spi_init(1, P1, P2, P3, 1000000, 0);
    CHECK("arm on a MASTER host -> -ENOTSUP, nothing queued", wrap_spi_slave_arm(1, tx, 4, 4) == -ENOTSUP && g_sl_queue_n == 0);
    CHECK("poll_result on a MASTER host -> -ENOTSUP", wrap_spi_slave_poll_result(1, rx, 4, &olen, 0) == -ENOTSUP && g_sl_get_n == 0);
}

/* ─ SLAVE-SPI-OVF / SPI-SAT ─ */
static void t4_spi_ovf(void)
{
    printf("[l4-spi-ovf] frame length safety: EOVERFLOW / EPROTO / sentinel word\n");
    uint8_t tx[32], rx[32], big[64];
    for (int i = 0; i < 64; i++) big[i] = (uint8_t)(0x80 + i);
    memset(tx, 0x55, sizeof(tx));
    size_t olen;
    l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    /* exactly cap */
    wrap_spi_slave_arm(1, tx, 8, 8); sl_frame(big, 8, 0); memset(rx, 0xA5, sizeof(rx)); olen = 99;
    CHECK("SLAVE-SPI-OVF: a frame of exactly cap bytes -> 0, out_len == cap", wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == 0 && olen == 8 && memcmp(rx, big, 8) == 0);
    /* cap + 1 */
    wrap_spi_slave_arm(1, tx, 8, 8); sl_frame(big, 9, 0); memset(rx, 0xA5, sizeof(rx)); olen = 99;
    CHECK("SLAVE-SPI-OVF: cap+1 bytes -> -EOVERFLOW and out_len == rx_capacity, truncated copy, never 0",
          wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == -EOVERFLOW && olen == 8 && memcmp(rx, big, 8) == 0 && rx[8] == 0xA5);
    CHECK("... slot released after the overflow (re-arm possible)", wrap_spi_slave_arm(1, tx, 8, 8) == 0);
    /* 13 bits */
    sl_frame(big, 1, 5); memset(rx, 0xA5, sizeof(rx)); olen = 99;
    CHECK("SLAVE-SPI-OVF: a frame cut inside a byte (13 bits) -> -EPROTO, out_len == 1, the partial byte NOT copied",
          wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == -EPROTO && olen == 1 && rx[0] == big[0] && rx[1] == 0xA5);
    /* shorter than cap */
    wrap_spi_slave_arm(1, tx, 8, 8); sl_frame(big, 3, 0); memset(rx, 0xA5, sizeof(rx));
    CHECK("a short frame (3 of 8) -> 0 with out_len 3, only 3 bytes copied", wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == 0 && olen == 3 && rx[2] == big[2] && rx[3] == 0xA5);
    /* 13 bits over cap -> still overflow wins */
    wrap_spi_slave_arm(1, tx, 8, 8); sl_frame(big, 9, 3); memset(rx, 0xA5, sizeof(rx));
    CHECK("9 bytes + 3 bits (over cap AND cut): -EOVERFLOW wins (the larger problem)", wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == -EOVERFLOW && olen == 8);
    /* tx longer than rx: cap is the max of both */
    wrap_spi_slave_arm(1, tx, 10, 4); sl_frame(big, 10, 0); memset(rx, 0xA5, sizeof(rx));
    CHECK("tx_len 10 > rx_capacity 4: a 10-byte frame is NOT an overflow (cap = max), out_len 10, only 4 bytes copied",
          wrap_spi_slave_poll_result(1, rx, 4, &olen, 5) == 0 && olen == 10 && rx[3] == big[3] && rx[4] == 0xA5);
    wrap_spi_slave_arm(1, tx, 10, 4); sl_frame(big, 11, 0);
    CHECK("... 11 bytes is", wrap_spi_slave_poll_result(1, rx, 4, &olen, 5) == -EOVERFLOW && olen == 4);
    CHECK("no UAF and no semaphore misuse over the whole sequence", g_uaf == 0 && g_sem_bad == 0 && g_sl_bad == 0);

    printf("[l4-spi-sat] the bit counter saturates at the armed length (hostile chip)\n");
    l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0); g_sl_sat = 1;
    wrap_spi_slave_arm(1, tx, 8, 8); sl_frame(big, 40, 0); memset(rx, 0xA5, sizeof(rx)); olen = 99;
    CHECK("SLAVE-SPI-SAT: a 40-byte frame against cap 8 with a SATURATING counter -> still -EOVERFLOW (the sentinel word keeps the overrun visible)",
          wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == -EOVERFLOW && olen == 8);
    wrap_spi_slave_arm(1, tx, 8, 8); sl_frame(big, 8, 0);
    CHECK("... and an exact 8-byte frame with the same chip is still 0 (the sentinel does not make exact frames fail)",
          wrap_spi_slave_poll_result(1, rx, 8, &olen, 5) == 0 && olen == 8);
    wrap_spi_slave_arm(1, tx, 5, 5); sl_frame(big, 6, 0);       /* cap 5 -> armed 8 + 4 = 12; 6 bytes saturate nowhere */
    CHECK("cap 5 (not word aligned): a 6-byte frame is an overflow too", wrap_spi_slave_poll_result(1, rx, 5, &olen, 5) == -EOVERFLOW && olen == 5);
    wrap_spi_slave_arm(1, tx, 5, 5); sl_frame(big, 50, 0);
    CHECK("cap 5: a 50-byte frame on the saturating chip -> -EOVERFLOW", wrap_spi_slave_poll_result(1, rx, 5, &olen, 5) == -EOVERFLOW);
}

/* ─ SLAVE-UART ─ */
static void t4_uart(void)
{
    printf("[l4-uart] uart_init_ex / uart_send_break / uart_poll_event\n");
    bool fresh; uint8_t ev; uint8_t data[300];
    memset(data, 0x31, sizeof(data));
    l4_reset();
    CHECK("data_bits 4 -> -EINVAL", espm_hw_gate_uart_ex_x(1, 115200, P1, P2, 4, 0, 1, &fresh) == -EINVAL);
    CHECK("data_bits 9 -> -EINVAL", espm_hw_gate_uart_ex_x(1, 115200, P1, P2, 9, 0, 1, &fresh) == -EINVAL);
    CHECK("parity 3 -> -EINVAL", espm_hw_gate_uart_ex_x(1, 115200, P1, P2, 8, 3, 1, &fresh) == -EINVAL);
    CHECK("stop_bits 0 -> -EINVAL", espm_hw_gate_uart_ex_x(1, 115200, P1, P2, 8, 0, 0, &fresh) == -EINVAL);
    CHECK("stop_bits 3 -> -EINVAL", espm_hw_gate_uart_ex_x(1, 115200, P1, P2, 8, 0, 3, &fresh) == -EINVAL);
    CHECK("baud 0 -> -EINVAL", espm_hw_gate_uart_ex_x(1, 0, P1, P2, 8, 0, 1, &fresh) == -EINVAL);
    CHECK("baud 5000001 -> -EINVAL, 5000000 accepted", espm_hw_gate_uart_ex_x(1, 5000001, P1, P2, 8, 0, 1, &fresh) == -EINVAL &&
          espm_hw_gate_uart_ex_x(1, 5000000, P1, P2, 8, 0, 1, &fresh) == 0);
    CHECK("no refusal above left a claim behind except the one accepted call", s_bus.owner[ESPM_BUS_UART][1] == 1);
    l4_reset();
    CHECK("init_ex 7E2 -> 0: queue of 32 events, frame mapped to the driver (7 bits, even, 2 stop)",
          wrap_uart_init_ex(1, 9600, P1, P2, 7, 1, 2) == 0 && g_u_last_qsize == 32 && g_u_last_cfg.data_bits == UART_DATA_7_BITS &&
          g_u_last_cfg.parity == UART_PARITY_EVEN && g_u_last_cfg.stop_bits == UART_STOP_BITS_2 && g_u_last_cfg.baud_rate == 9600 &&
          s_uart[1].role == ESPM_ROLE_SLAVE && s_uart[1].q != NULL);
    l4_reset(); wrap_uart_init_ex(1, 9600, P1, P2, 5, 2, 1);
    CHECK("init_ex 5O1 -> 5 bits, odd, 1 stop", g_u_last_cfg.data_bits == UART_DATA_5_BITS && g_u_last_cfg.parity == UART_PARITY_ODD && g_u_last_cfg.stop_bits == UART_STOP_BITS_1);
    l4_reset(); wrap_uart_init_ex(1, 9600, P1, P2, 8, 0, 1);
    CHECK("init_ex 8N1 -> parity disabled", g_u_last_cfg.parity == UART_PARITY_DISABLE && g_u_last_cfg.data_bits == UART_DATA_8_BITS);
    l4_reset(); g_u_inst_rc = ESP_ERR_INVALID_STATE;
    CHECK("install INVALID_STATE on a FREE port -> -EBUSY, claim given back", wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1) == -EBUSY && s_bus.owner[ESPM_BUS_UART][1] == 0);
    l4_reset(); g_u_inst_rc = ESP_ERR_NO_MEM;
    CHECK("install NO_MEM -> -ENOMEM", wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1) == -ENOMEM);
    l4_reset(); g_u_param_rc = ESP_ERR_INVALID_ARG;
    CHECK("param_config INVALID_ARG -> -EINVAL", wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1) == -EINVAL && s_bus.owner[ESPM_BUS_UART][1] == 0);
    l4_reset(); g_u_setpin_rc = ESP_FAIL;
    CHECK("set_pin failure -> -EIO", wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1) == -EIO);
    /* send_break */
    l4_reset();
    CHECK("send_break without a claim -> -EPERM", wrap_uart_send_break(1, data, 4, 10) == -EPERM);
    wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1);
    CHECK("send_break: data NULL -> -EINVAL", wrap_uart_send_break(1, NULL, 4, 10) == -EINVAL);
    CHECK("send_break: len 0 -> -EINVAL (a pure break is not expressible: the IDF wants size > 0)", wrap_uart_send_break(1, data, 0, 10) == -EINVAL);
    CHECK("send_break: len 257 -> -EINVAL", wrap_uart_send_break(1, data, 257, 10) == -EINVAL);
    CHECK("send_break: break_bits 0 -> -EINVAL", wrap_uart_send_break(1, data, 4, 0) == -EINVAL);
    CHECK("send_break: break_bits 256 -> -EINVAL", wrap_uart_send_break(1, data, 4, 256) == -EINVAL);
    CHECK("... none of the refusals reached the driver", g_u_brk_n == 0);
    CHECK("send_break 4 bytes + 20 bits -> 4 (everything goes out), driver got the bytes and the break length",
          wrap_uart_send_break(1, data, 4, 20) == 4 && g_u_brk_n == 1 && g_u_brk_len == 4 && g_u_brk_bits == 20 && g_u_brk_data[0] == 0x31);
    CHECK("send_break max (256 bytes, 255 bits) at 115200 -> 256", wrap_uart_send_break(1, data, 256, 255) == 256);
    g_u_brk_rc_set = 1; g_u_brk_rc = -1;
    CHECK("driver -1 -> -EIO (never -1)", wrap_uart_send_break(1, data, 4, 20) == -EIO);
    g_u_brk_rc_set = 1; g_u_brk_rc = 2;
    CHECK("driver sent only 2 of 4 -> -EIO, never a partial count", wrap_uart_send_break(1, data, 4, 20) == -EIO);
    g_u_brk_rc_set = 0;
    /* SLAVE-UART: duration cap */
    l4_reset(); wrap_uart_init_ex(1, 300, P1, P2, 8, 0, 1);
    CHECK("SLAVE-UART: send_break at 300 baud with len 256 -> -ERANGE and 0 byte emitted", wrap_uart_send_break(1, data, 256, 10) == -ERANGE && g_u_brk_n == 0);
    l4_reset(); wrap_uart_init_ex(1, 500, P1, P2, 8, 0, 1);
    CHECK("estimate == 5000 ms exactly (200 bytes, 100 bits, 500 baud) is allowed", wrap_uart_send_break(1, data, 200, 100) == 200 && g_u_brk_n == 1);
    CHECK("estimate 5002 ms (one more bit... two) -> -ERANGE, nothing emitted", wrap_uart_send_break(1, data, 200, 101) == -ERANGE && g_u_brk_n == 1);
    l4_reset(); wrap_uart_init(1, 600, P1, P2);
    CHECK("send_break is legal on a plain uart_init port and uses ITS baud (600: 256 bytes -> -ERANGE, 8 bytes fine)",
          wrap_uart_send_break(1, data, 256, 10) == -ERANGE && wrap_uart_send_break(1, data, 8, 10) == 8);
    /* poll_event + drain */
    l4_reset(); wrap_uart_init_ex(1, 115200, P1, P2, 8, 1, 1);
    CHECK("poll_event: evt_type NULL -> -EINVAL", wrap_uart_poll_event(1, NULL, 0) == -EINVAL);
    CHECK("poll_event: timeout 5001 -> -EINVAL", wrap_uart_poll_event(1, &ev, 5001) == -EINVAL);
    ev = 0xEE;
    CHECK("poll_event with nothing: -ETIMEDOUT and *evt_type = 0", wrap_uart_poll_event(1, &ev, 0) == -ETIMEDOUT && ev == 0);
    fq_push(1, UART_DATA); fq_push(1, UART_DATA); fq_push(1, UART_PARITY_ERR);
    ev = 0xEE;
    CHECK("SLAVE-UART: queue [DATA, DATA, PARITY_ERR] -> poll_event returns PARITY_ERR, not the DATA",
          wrap_uart_poll_event(1, &ev, 0) == 0 && ev == ESPM_UART_EVT_PARITY_ERR);
    CHECK("... the DATA are gone, nothing left: next poll -> -ETIMEDOUT", wrap_uart_poll_event(1, &ev, 0) == -ETIMEDOUT && fq_left(1) == 0);
    fq_push(1, UART_BREAK); fq_push(1, UART_DATA); fq_push(1, UART_BREAK);
    CHECK("SLAVE-UART: two BREAK -> ONE BREAK event (coalesced bits, not a counter)", wrap_uart_poll_event(1, &ev, 0) == 0 && ev == ESPM_UART_EVT_BREAK);
    CHECK("... then -ETIMEDOUT", wrap_uart_poll_event(1, &ev, 0) == -ETIMEDOUT);
    fq_push(1, UART_FRAME_ERR);
    CHECK("FRAME_ERR -> 3", wrap_uart_poll_event(1, &ev, 0) == 0 && ev == ESPM_UART_EVT_FRAME_ERR);
    fq_push(1, UART_FIFO_OVF);
    CHECK("FIFO_OVF -> 4", wrap_uart_poll_event(1, &ev, 0) == 0 && ev == ESPM_UART_EVT_OVERFLOW);
    fq_push(1, UART_BUFFER_FULL);
    CHECK("BUFFER_FULL -> 4 as well", wrap_uart_poll_event(1, &ev, 0) == 0 && ev == ESPM_UART_EVT_OVERFLOW);
    fq_push(1, UART_PATTERN_DET); fq_push(1, UART_DATA_BREAK);
    CHECK("events that are not faults (PATTERN_DET, DATA_BREAK) never surface", wrap_uart_poll_event(1, &ev, 0) == -ETIMEDOUT);
    fq_push(1, UART_FIFO_OVF); fq_push(1, UART_FRAME_ERR); fq_push(1, UART_BREAK); fq_push(1, UART_PARITY_ERR);
    CHECK("four faults at once come out one per call, lowest code first (1,2,3,4)",
          wrap_uart_poll_event(1, &ev, 0) == 0 && ev == 1 && wrap_uart_poll_event(1, &ev, 0) == 0 && ev == 2 &&
          wrap_uart_poll_event(1, &ev, 0) == 0 && ev == 3 && wrap_uart_poll_event(1, &ev, 0) == 0 && ev == 4 &&
          wrap_uart_poll_event(1, &ev, 0) == -ETIMEDOUT);
    fq_late(1, UART_PARITY_ERR); ev = 0;
    CHECK("an event arriving WHILE poll_event waits is returned", wrap_uart_poll_event(1, &ev, 50) == 0 && ev == ESPM_UART_EVT_PARITY_ERR);
    fq_late(1, UART_DATA); fq_late(1, UART_BREAK);
    CHECK("a DATA chunk arriving during the wait does not end it, the following BREAK does", wrap_uart_poll_event(1, &ev, 50) == 0 && ev == ESPM_UART_EVT_BREAK);
    /* read drains */
    fq_push(1, UART_DATA); fq_push(1, UART_FRAME_ERR); fq_push(1, UART_DATA);
    g_u_read_rc = 3;
    CHECK("SLAVE-UART: uart_read on an init_ex port still reads (legal), returns the driver count", wrap_uart_read(1, data, 16, 0) == 3);
    CHECK("... and DRAINED the queue into the sticky mask (queue empty, FRAME_ERR latched)",
          fq_left(1) == 0 && (s_uart_pending[1] & (1u << ESPM_UART_EVT_FRAME_ERR)));
    int r0 = g_q_recv_n;
    CHECK("... so a later poll_event returns the fault", wrap_uart_poll_event(1, &ev, 0) == 0 && ev == ESPM_UART_EVT_FRAME_ERR && g_q_recv_n > r0);
    CHECK("a faulted uart_read after the drain maps the driver -1 to -EINVAL (never -EPERM)", (g_u_read_rc = -1, wrap_uart_read(1, data, 16, 0)) == -EINVAL);
    g_u_read_rc = 0;
    /* plain port */
    l4_reset(); wrap_uart_init(1, 115200, P1, P2);
    CHECK("poll_event on a port opened by uart_init (no queue) -> -ENOTSUP", wrap_uart_poll_event(1, &ev, 0) == -ENOTSUP);
    CHECK("uart_read on a plain port does not touch any queue", wrap_uart_read(1, data, 4, 0) == 0 && g_q_recv_n == 0);
    l4_reset();
    CHECK("poll_event without a claim -> -EPERM, *evt_type untouched", (ev = 0xEE, wrap_uart_poll_event(1, &ev, 0)) == -EPERM && ev == 0xEE);
    /* hardening: the fake queue refuses a foreign handle, so a green run above is not vacuous */
    int m0 = g_l4_misuse; uart_event_t uev; int bogus = 5;
    CHECK("fake hardening: xQueueReceive on a foreign handle FAILS and is counted", xQueueReceive(&bogus, &uev, 0) == pdFALSE && g_l4_misuse == m0 + 1);
    g_l4_misuse = m0;
    /* mutation pass: the check above only proves the FOREIGN case (a pointer outside g_fq); the magic test that
     * catches a FREED / ZEROED handle (the case the file header promises) was removable with no test red. */
    l4_reset(); wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1);
    QueueHandle_t stale = s_uart[1].q;
    CHECK("sanity: a live queue handle is accepted and NOT counted", xQueueReceive(stale, &uev, 0) == pdFALSE && g_l4_misuse == m0);
    uart_driver_delete(1);                                       /* the driver frees its queue: the handle is now stale */
    CHECK("fake hardening: xQueueReceive on a FREED (zeroed) handle FAILS and is counted", xQueueReceive(stale, &uev, 0) == pdFALSE && g_l4_misuse == m0 + 1);
    g_l4_misuse = m0;
    CHECK("no queue misuse over the whole UART test", g_l4_misuse == 0);
    /* the UAF detector of heap_caps_free is ALIVE (every "g_uaf == 0" of this group is vacuous otherwise: removing the
     * increment turned no test red) */
    { void *p = malloc(8); int u0 = g_uaf; owned_add(p);
      heap_caps_free(p);                                         /* freeing a buffer the "DMA" still owns */
      CHECK("fake hardening: freeing a buffer owned by an armed transaction IS counted as a use-after-free", g_uaf == u0 + 1);
      owned_del(p); g_uaf = u0; }
}

/* ─ SLAVE-ROLE ─ */
static void t4_role(void)
{
    printf("[l4-role] role guard, both orders, every family\n");
    for (int f = 0; f < F4_N; f++) {
        char m[160];
        l4_reset();
        int rc = slave_up(f); int c0 = cfg_calls(f);
        snprintf(m, sizeof m, "%s: slave first, then master init -> -EBUSY, NO configuration call made", F4_NAME[f]);
        CHECK(m, rc == 0 && master_up(f) == -EBUSY && cfg_calls(f) == c0);
        snprintf(m, sizeof m, "%s: the slave state is intact after the refused master init", F4_NAME[f]);
        CHECK(m, (f == F4_I2C ? (s_i2c[0].up && s_i2c[0].role == ESPM_ROLE_SLAVE) :
                  f == F4_SPI ? (s_spi_role[1] == ESPM_ROLE_SLAVE && s_spis[1].active && !s_spi[1].active) :
                                (s_uart[1].up && s_uart[1].role == ESPM_ROLE_SLAVE && s_uart[1].q)) && dels(f) == 0 &&
                 s_bus.owner[F4_TYPE[f]][F4_IDX[f]] == 1);
        l4_reset();
        rc = master_up(f); c0 = cfg_calls(f);
        snprintf(m, sizeof m, "%s: master first, then slave init -> -EBUSY, NO configuration call made", F4_NAME[f]);
        CHECK(m, rc == 0 && slave_up(f) == -EBUSY && cfg_calls(f) == c0);
        snprintf(m, sizeof m, "%s: the master state is intact after the refused slave init", F4_NAME[f]);
        CHECK(m, (f == F4_I2C ? (s_i2c[0].up && s_i2c[0].role == ESPM_ROLE_MASTER) :
                  f == F4_SPI ? (s_spi_role[1] == ESPM_ROLE_MASTER && s_spi[1].active && !s_spis[1].active) :
                                (s_uart[1].up && s_uart[1].role == ESPM_ROLE_MASTER)) && s_bus.owner[F4_TYPE[f]][F4_IDX[f]] == 1);
        l4_reset();
        slave_up(f); master_up(f);
        snprintf(m, sizeof m, "%s: the refused master init did not give the claim back (module still holds its slave bus)", F4_NAME[f]);
        CHECK(m, s_bus.owner[F4_TYPE[f]][F4_IDX[f]] == 1);
    }
    /* SLAVE-ROLE-STATE (mutation pass): in the loop above a MASTER's recorded parameters can
     * never equal a slave request (data_bits 0 / addr7 0 are not legal), so the PARAMETER comparison
     * alone refuses the slave init and the ROLE term of the guard was never exercised (removing it was
     * not seen). Forge a master whose recorded parameters ARE the slave's: only the role can refuse it. */
    l4_reset(); master_up(F4_UART);
    s_uart[1].data_bits = 8; s_uart[1].parity = 1; s_uart[1].stop_bits = 1;     /* == slave_up(F4_UART) */
    CHECK("uart: a MASTER whose recorded parameters equal the slave request is STILL refused (the role, not the parameters)",
          slave_up(F4_UART) == -EBUSY && s_uart[1].role == ESPM_ROLE_MASTER && g_u_inst_n == 1);
    l4_reset(); master_up(F4_I2C);
    s_i2c[0].addr7 = 0x42;                                                      /* == slave_up(F4_I2C) */
    CHECK("i2c: a MASTER whose recorded parameters equal the slave request is STILL refused (the role, not the parameters)",
          slave_up(F4_I2C) == -EBUSY && s_i2c[0].role == ESPM_ROLE_MASTER && g_i2_inst_n == 1);
    /* calls in the wrong role: ENOTSUP, driver untouched */
    uint8_t b[16] = {0}; size_t ol = 0; uint8_t ev;
    l4_reset(); slave_up(F4_I2C);
    CHECK("i2c_write on a SLAVE port -> -ENOTSUP, driver untouched", wrap_i2c_write(0, 0x50, b, 2) == -ENOTSUP && g_i2_cmd_begin_n == 0);
    CHECK("i2c_read on a SLAVE port -> -ENOTSUP", wrap_i2c_read(0, 0x50, b, 2) == -ENOTSUP && g_i2_cmd_begin_n == 0);
    CHECK("i2c_xfer on a SLAVE port -> -ENOTSUP", wrap_i2c_xfer(0, 0x50, b, 1, b, 1, 10) == -ENOTSUP && g_i2_cmd_begin_n == 0);
    CHECK("i2c_xfer argument errors still come first (-EINVAL beats -ENOTSUP)", wrap_i2c_xfer(0, 0x50, NULL, 1, b, 1, 10) == -EINVAL);
    g_current = B;
    CHECK("i2c_write by a non-owner stays -EPERM (possession before role)", wrap_i2c_write(0, 0x50, b, 2) == -EPERM);
    l4_reset(); master_up(F4_I2C);
    CHECK("sanity: the same i2c_write on a MASTER port reaches the driver", wrap_i2c_write(0, 0x50, b, 2) == 0 && g_i2_cmd_begin_n == 1);
    CHECK("sanity: i2c_xfer on a MASTER port reaches the driver", wrap_i2c_xfer(0, 0x50, b, 1, b, 1, 10) == 2 && g_i2_cmd_begin_n == 2);
    l4_reset(); slave_up(F4_SPI);
    CHECK("spi_transfer on a SLAVE host -> -ENOTSUP, nothing queued, no leak",
          wrap_spi_transfer(1, P5, b, b, 4, 20) == -ENOTSUP && g_queue_calls == 0 && g_uaf == 0);
    l4_reset(); master_up(F4_SPI);
    CHECK("sanity: spi_transfer on a MASTER host goes through", wrap_spi_transfer(1, P5, b, b, 4, 20) == 0 && g_queue_calls == 1);
    (void)ol; (void)ev;
    l4_reset(); slave_up(F4_UART);
    g_u_read_rc = 2;
    CHECK("uart_read on an init_ex port is legal", wrap_uart_read(1, b, 4, 0) == 2);
    CHECK("uart_send_break is legal on an init_ex port", wrap_uart_send_break(1, b, 2, 10) == 2);
    g_u_read_rc = 0;
    /* teardown resets the role: a clean slate for the next claimer */
    for (int f = 0; f < F4_N; f++) {
        char m[160];
        l4_reset(); g_current = A; slave_up(f);
        _release_buses_clean(&s_entries[0]);
        g_current = B; g_del_use_real = 1;
        snprintf(m, sizeof m, "%s: after A's slave bus is torn down at B's claim, B can open it as MASTER", F4_NAME[f]);
        CHECK(m, master_up(f) == 0);
        l4_reset(); g_current = A; master_up(f);
        _release_buses_clean(&s_entries[0]);
        g_current = B; g_del_use_real = 1;
        snprintf(m, sizeof m, "%s: after A's master bus is torn down at B's claim, B can open it as SLAVE", F4_NAME[f]);
        CHECK(m, slave_up(f) == 0);
    }
    CHECK("no semaphore handle was ever used wiped (role state is memset, the locks live outside it)", g_sem_bad == 0);
}

/* ─ SLAVE-POSS ─ */
static void t4_poss(void)
{
    printf("[l4-poss] possession through the real registry\n");
    uint8_t b[16] = {0}, ev; size_t ol;
    for (int f = 0; f < F4_N; f++) {
        char m[160];
        l4_reset(); slave_up(f);
        g_current = B;
        snprintf(m, sizeof m, "%s: B as MASTER on A's slave bus -> -EBUSY", F4_NAME[f]);
        CHECK(m, master_up(f) == -EBUSY);
        snprintf(m, sizeof m, "%s: B as SLAVE on A's slave bus -> -EBUSY", F4_NAME[f]);
        CHECK(m, slave_up(f) == -EBUSY);
        snprintf(m, sizeof m, "%s: B's claim refused leaves A's claim alone", F4_NAME[f]);
        CHECK(m, s_bus.owner[F4_TYPE[f]][F4_IDX[f]] == 1);
        g_current = A;
        s_entries[0].in_use = 1;                               /* a borrower is alive */
        espm_registry_on_module_killed("modA", NULL);
        g_current = B;
        snprintf(m, sizeof m, "%s: A killed with a borrower alive: B -> -EBUSY (still HELD(A), never FREE)", F4_NAME[f]);
        CHECK(m, slave_up(f) == -EBUSY && s_bus.owner[F4_TYPE[f]][F4_IDX[f]] == 1);
    }
    l4_reset(); slave_up(F4_I2C); slave_up(F4_SPI); slave_up(F4_UART);
    g_current = B;
    CHECK("I/O of B without a claim -> -EPERM (set_response, poll_write, arm, poll_result, send_break, poll_event)",
          wrap_i2c_slave_set_response(0, b, 2) == -EPERM && wrap_i2c_slave_poll_write(0, b, 2, 0) == -EPERM &&
          wrap_spi_slave_arm(1, b, 2, 2) == -EPERM && wrap_spi_slave_poll_result(1, b, 2, &ol, 0) == -EPERM &&
          wrap_uart_send_break(1, b, 2, 4) == -EPERM && wrap_uart_poll_event(1, &ev, 0) == -EPERM);
    /* a child of a module that is dying */
    l4_reset();
    s_children[0].handle = (TaskHandle_t)0x1111; strcpy(s_children[0].owner, "modA");
    g_current = A; slave_up(F4_I2C); slave_up(F4_SPI); slave_up(F4_UART);
    g_current = (TaskHandle_t)0x1111;
    CHECK("a live module's child can use the bus", wrap_i2c_slave_set_response(0, b, 2) == 2);
    s_entries[0].in_use = 1; g_current = A;
    espm_registry_on_module_killed("modA", NULL);
    g_current = (TaskHandle_t)0x1111;
    CHECK("child of a DYING module -> -EPERM on every slave syscall",
          wrap_i2c_slave_set_response(0, b, 2) == -EPERM && wrap_i2c_slave_poll_write(0, b, 2, 0) == -EPERM &&
          wrap_spi_slave_arm(1, b, 2, 2) == -EPERM && wrap_spi_slave_poll_result(1, b, 2, &ol, 0) == -EPERM &&
          wrap_uart_send_break(1, b, 2, 4) == -EPERM && wrap_uart_poll_event(1, &ev, 0) == -EPERM);
}

/* ─ driver removal only at the claim of a DIRTY bus, on the claimer's task ─ */
static void t4_h1(void)
{
    printf("[l4-h1] driver removal only at the claim of a DIRTY bus, on the claimer's task\n");
    bool fresh;
    for (int f = 0; f < F4_N; f++) {
        char m[200];
        /* on_module_killed, _release_buses_clean, _finish_teardown: table only, never a removal */
        l4_reset(); slave_up(f); if (f == F4_SPI) wrap_spi_slave_arm(1, m, 1, 1);
        g_del_use_real = 1; g_del_in_panic_ctx = 1;
        espm_registry_on_module_killed("modA", NULL);
        snprintf(m, sizeof m, "%s: kill path (panic context): no driver removal, bus DIRTY", F4_NAME[f]);
        CHECK(m, g_del_calls == 0 && g_del_violation == 0 && dels(f) == 0 && s_bus.owner[F4_TYPE[f]][F4_IDX[f]] == ESPM_BUS_DIRTY);
        l4_reset(); g_current = A; slave_up(f);
        g_del_use_real = 1; g_del_in_panic_ctx = 1;
        _release_buses_clean(&s_entries[0]); _finish_teardown(&s_entries[0]);
        snprintf(m, sizeof m, "%s: clean unload (dispatcher context): no driver removal, bus DIRTY", F4_NAME[f]);
        CHECK(m, g_del_calls == 0 && g_del_violation == 0 && dels(f) == 0 && s_bus.owner[F4_TYPE[f]][F4_IDX[f]] == ESPM_BUS_DIRTY);
        g_del_in_panic_ctx = 0;
        /* claim from the borrowed dispatcher: EAGAIN, nothing removed */
        l4_reset(); g_current = A; slave_up(f);
        _release_buses_clean(&s_entries[0]);
        TaskHandle_t disp = (TaskHandle_t)0x3000;
        s_entries[0].borrower = disp; g_current = disp; g_del_use_real = 1;
        int bus_ty = F4_TYPE[f], bus_ix = F4_IDX[f];
        int rc = (f == F4_I2C) ? espm_hw_gate_i2c_slave_x(0, 0x42, P1, P2, &fresh) :
                 (f == F4_SPI) ? espm_hw_gate_spi_slave_x(1, P1, P2, P3, P4, 0, &fresh) :
                                 espm_hw_gate_uart_ex_x(1, 115200, P1, P2, 8, 0, 1, &fresh);
        snprintf(m, sizeof m, "%s: DIRTY claim on the borrowed dispatcher -> -EAGAIN, 0 removal, bus still DIRTY", F4_NAME[f]);
        CHECK(m, rc == -EAGAIN && g_del_calls == 0 && dels(f) == 0 && s_bus.owner[bus_ty][bus_ix] == ESPM_BUS_DIRTY);
        g_current = A;
        rc = slave_up(f);
        snprintf(m, sizeof m, "%s: the same claim from the module's own task -> exactly ONE removal, then HELD", F4_NAME[f]);
        CHECK(m, rc == 0 && g_del_calls == 1 && dels(f) == 1 && s_bus.owner[bus_ty][bus_ix] == 1);
    }
}

/* ─ the SPI slave host is not lost */
static int g_bt_free_before, g_bt_free_n; static void *g_bt_tx, *g_bt_rx;
static void bounce_hook(void *p)
{
    if (p && (p == g_bt_tx || p == g_bt_rx)) { g_bt_free_n++; if (g_sl_free_n == 0) g_bt_free_before++; }
}
static void t4_t2(void)
{
    printf("[l4-t2] a DIRTY slave host is torn down with spi_slave_free, bounce freed AFTER it\n");
    uint8_t tx[8] = {1,2,3,4,5,6,7,8};
    l4_reset(); g_current = A;
    wrap_spi_slave_init(1, P1, P2, P3, P4, 0); wrap_spi_slave_arm(1, tx, 8, 8);
    g_bt_tx = s_spis[1].dma_tx; g_bt_rx = s_spis[1].dma_rx; g_bt_free_n = g_bt_free_before = 0; g_free_hook = bounce_hook;
    CHECK("an armed slave host owns two bounce buffers", g_bt_tx && g_bt_rx && g_bt_tx != g_bt_rx);
    _release_buses_clean(&s_entries[0]);
    CHECK("clean unload: host DIRTY, spi_slave_free NOT called yet, bounce still allocated", s_bus.owner[ESPM_BUS_SPI][1] == ESPM_BUS_DIRTY && g_sl_free_n == 0 && g_bt_free_n == 0);
    g_current = B; g_del_use_real = 1;
    CHECK("B claims the host (as MASTER) -> succeeds", wrap_spi_init(1, P1, P2, P3, 1000000, 0) == 0);
    CHECK("spi_slave_free called exactly ONCE", g_sl_free_n == 1);
    CHECK("both bounce buffers freed, and only AFTER spi_slave_free", g_bt_free_n == 2 && g_bt_free_before == 0);
    CHECK("role back to MASTER, slave state wiped, the master driver was installed", s_spi_role[1] == ESPM_ROLE_MASTER && !s_spis[1].active && s_spi[1].active && g_init_calls == 1);
    CHECK("the master path (spi_bus_free) was NOT used for the slave host", g_free_calls == 0);
    CHECK("no bounce freed while the 'DMA' owned it", g_uaf == 0);
    /* spi_slave_free fails */
    l4_reset(); g_current = A;
    wrap_spi_slave_init(1, P1, P2, P3, P4, 0); wrap_spi_slave_arm(1, tx, 8, 8);
    g_bt_tx = s_spis[1].dma_tx; g_bt_rx = s_spis[1].dma_rx; g_bt_free_n = g_bt_free_before = 0; g_free_hook = bounce_hook;
    _release_buses_clean(&s_entries[0]);
    g_sl_free_rc = ESP_FAIL; g_current = B; g_del_use_real = 1;
    CHECK("spi_slave_free fails -> B's claim -EBUSY, host QUARANTINED (0xFF)",
          wrap_spi_slave_init(1, P1, P2, P3, P4, 0) == -EBUSY && s_bus.owner[ESPM_BUS_SPI][1] == ESPM_BUS_QUARANTINED && g_sl_free_n == 1);
    CHECK("the bounce buffers are NOT freed (leaked on purpose: a DMA may still write)", g_bt_free_n == 0 && g_uaf == 0);
    g_sl_free_rc = ESP_OK;
    CHECK("... and nobody can claim it afterwards", wrap_spi_slave_init(1, P1, P2, P3, P4, 0) == -EBUSY && g_sl_free_n == 1);
    /* idle slave host (never armed) */
    l4_reset(); g_current = A;
    wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    _release_buses_clean(&s_entries[0]);
    g_current = B; g_del_use_real = 1;
    CHECK("a slave host never armed: freed with spi_slave_free, no bounce, B takes it as slave", wrap_spi_slave_init(1, P1, P2, P3, P4, SPIS_TEST_MODE) == 0 && g_sl_free_n == 1 && g_sl_init_n == 2);
    /* the lock on teardown is bounded */
    l4_reset(); g_current = A;
    wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    _release_buses_clean(&s_entries[0]);
    xSemaphoreTake(s_spi_lock[1], 0);
    g_current = B; g_del_use_real = 1;
    CHECK("teardown with the host lock held elsewhere gives up in its bound -> QUARANTINED, spi_slave_free not called",
          wrap_spi_slave_init(1, P1, P2, P3, P4, 0) == -EBUSY && g_sl_free_n == 0 && s_bus.owner[ESPM_BUS_SPI][1] == ESPM_BUS_QUARANTINED);
    xSemaphoreGive(s_spi_lock[1]);
    g_free_hook = NULL;
    /* UART / I2C teardown: state reset at success only */
    l4_reset(); g_current = A;
    wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1); fq_push(1, UART_BREAK);
    { uint8_t e; wrap_uart_read(1, &e, 1, 0); }
    CHECK("uart: a latched fault exists before teardown", s_uart_pending[1] != 0);
    _release_buses_clean(&s_entries[0]);
    g_current = B; g_del_use_real = 1;
    CHECK("uart: B takes the port, uart_driver_delete once, sticky faults and role forgotten",
          wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1) == 0 && g_uart_del == 1 && s_uart_pending[1] == 0 && s_uart[1].role == ESPM_ROLE_SLAVE);
    l4_reset(); g_current = A; wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1);
    _release_buses_clean(&s_entries[0]);
    g_uart_del_rc = ESP_FAIL; g_current = B; g_del_use_real = 1;
    CHECK("uart: uart_driver_delete fails -> QUARANTINED, the role state is kept (not reset on failure)",
          wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1) == -EBUSY && s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_QUARANTINED && s_uart[1].role == ESPM_ROLE_SLAVE);
    l4_reset(); g_current = A; wrap_i2c_slave_init(0, 0x42, P1, P2);
    _release_buses_clean(&s_entries[0]);
    g_i2_del_rc = ESP_FAIL; g_current = B; g_del_use_real = 1;
    CHECK("i2c: i2c_driver_delete fails -> QUARANTINED", wrap_i2c_slave_init(0, 0x42, P1, P2) == -EBUSY && s_bus.owner[ESPM_BUS_I2C][0] == ESPM_BUS_QUARANTINED);
    /* T-G: the bounded lock on teardown, UART and I2C (until now only SPI was covered) */
    l4_reset(); g_current = A; wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1);
    _release_buses_clean(&s_entries[0]);
    xSemaphoreTake(s_uart_lock[1], 0);
    g_current = B; g_del_use_real = 1;
    CHECK("uart: teardown with the port lock held elsewhere gives up in its bound -> QUARANTINED, uart_driver_delete not called, state kept",
          wrap_uart_init_ex(1, 115200, P1, P2, 8, 0, 1) == -EBUSY && g_uart_del == 0 && s_bus.owner[ESPM_BUS_UART][1] == ESPM_BUS_QUARANTINED && s_uart[1].role == ESPM_ROLE_SLAVE);
    xSemaphoreGive(s_uart_lock[1]);
    l4_reset(); g_current = A; wrap_i2c_slave_init(0, 0x42, P1, P2);
    _release_buses_clean(&s_entries[0]);
    xSemaphoreTake(s_i2c_lock[0], 0);
    g_current = B; g_del_use_real = 1;
    CHECK("i2c: teardown with the port lock held elsewhere gives up in its bound -> QUARANTINED, i2c_driver_delete not called, state kept",
          wrap_i2c_slave_init(0, 0x42, P1, P2) == -EBUSY && dels(F4_I2C) == 0 && s_bus.owner[ESPM_BUS_I2C][0] == ESPM_BUS_QUARANTINED && s_i2c[0].role == ESPM_ROLE_SLAVE);
    xSemaphoreGive(s_i2c_lock[0]);
}

/* ─ one configuration per module life */
static void t4_d6(void)
{
    printf("[l4-d6] repeated init: same parameters -> 0 and nothing reinstalled, different -> -EBUSY\n");
    char m[160];
    for (int f = 0; f < F4_N; f++) {
        l4_reset();
        slave_up(f); int c0 = cfg_calls(f), d0 = dels(f);
        snprintf(m, sizeof m, "%s: identical re-init -> 0, no configuration call, no driver removal", F4_NAME[f]);
        CHECK(m, slave_up(f) == 0 && cfg_calls(f) == c0 && dels(f) == d0);
    }
    l4_reset(); wrap_i2c_slave_init(0, 0x42, P1, P2);
    CHECK("i2c: different addr7 -> -EBUSY", wrap_i2c_slave_init(0, 0x43, P1, P2) == -EBUSY);
    CHECK("i2c: different SDA -> -EBUSY", wrap_i2c_slave_init(0, 0x42, P3, P2) == -EBUSY);
    CHECK("i2c: different SCL -> -EBUSY", wrap_i2c_slave_init(0, 0x42, P1, P3) == -EBUSY);
    CHECK("i2c: nothing was reconfigured by the refusals", g_i2_param_n == 1 && g_i2_inst_n == 1 && s_i2c[0].addr7 == 0x42);
    l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    CHECK("spi: different MOSI/MISO/SCLK/CS/mode -> -EBUSY (each)",
          wrap_spi_slave_init(1, P5, P2, P3, P4, 0) == -EBUSY && wrap_spi_slave_init(1, P1, P5, P3, P4, 0) == -EBUSY &&
          wrap_spi_slave_init(1, P1, P2, P5, P4, 0) == -EBUSY && wrap_spi_slave_init(1, P1, P2, P3, P5, 0) == -EBUSY &&
          wrap_spi_slave_init(1, P1, P2, P3, P4, 2) == -EBUSY);
    CHECK("spi: nothing was reinstalled, the live transaction path is intact", g_sl_init_n == 1 && g_sl_free_n == 0 && wrap_spi_slave_arm(1, m, 1, 1) == 0);
    CHECK("spi: re-init while a transaction is armed is still 0 (same params) and does not disturb it",
          wrap_spi_slave_init(1, P1, P2, P3, P4, 0) == 0 && s_spis[1].phase == ESPM_SPIS_ARMED && g_sl_init_n == 1);
    l4_reset(); wrap_uart_init_ex(1, 115200, P1, P2, 8, 1, 1);
    CHECK("uart: different baud / tx / rx / bits / parity / stop -> -EBUSY (each)",
          wrap_uart_init_ex(1, 9600, P1, P2, 8, 1, 1) == -EBUSY && wrap_uart_init_ex(1, 115200, P3, P2, 8, 1, 1) == -EBUSY &&
          wrap_uart_init_ex(1, 115200, P1, P3, 8, 1, 1) == -EBUSY && wrap_uart_init_ex(1, 115200, P1, P2, 7, 1, 1) == -EBUSY &&
          wrap_uart_init_ex(1, 115200, P1, P2, 8, 2, 1) == -EBUSY && wrap_uart_init_ex(1, 115200, P1, P2, 8, 1, 2) == -EBUSY);
    CHECK("uart: nothing reinstalled (one install, one param_config), queue handle unchanged", g_u_inst_n == 1 && g_u_param_n == 1 && g_uart_del == 0 && s_uart[1].q == &g_fq[1]);
    CHECK("uart: a repeated plain uart_init (baud change) stays legal on a MASTER port",
          (l4_reset(), wrap_uart_init(1, 115200, P1, P2) == 0 && wrap_uart_init(1, 9600, P1, P2) == 0 && s_uart[1].baud == 9600));
    CHECK("lock handles survive: no use of a wiped semaphore", g_sem_bad == 0);
}

/* ─ SLAVE-RELOCK ─ possession is re-checked once the resource lock is ours, EVERY slave transfer syscall ─ */
static volatile int g_rl4_op, g_rl4_rc;
static void *rl4_th(void *a)
{
    (void)a;
    uint8_t b[16] = {1,2,3,4}, ev = 0xEE; size_t ol = 0;
    switch (g_rl4_op) {
    case 0: g_rl4_rc = wrap_i2c_slave_set_response(0, b, 4); break;
    case 1: g_rl4_rc = wrap_i2c_slave_poll_write(0, b, 8, 0); break;
    case 2: g_rl4_rc = wrap_spi_slave_arm(1, b, 4, 4); break;
    case 3: g_rl4_rc = wrap_spi_slave_poll_result(1, b, 4, &ol, 0); break;
    case 4: g_rl4_rc = wrap_uart_send_break(1, b, 4, 8); break;
    case 5: g_rl4_rc = wrap_uart_poll_event(1, &ev, 0); break;
    default: g_rl4_rc = wrap_uart_read(1, b, 4, 0); break;
    }
    return NULL;
}
static void release_a_lost_bus_hook(void) { espm_registry_bus_release(ESPM_BUS_SPI, 1); }
static void t4_relock(void)
{
    printf("[l4-relock] possession re-checked after the resource lock, every slave transfer syscall\n");
    static const char *nm[7] = { "i2c_slave_set_response", "i2c_slave_poll_write", "spi_slave_arm", "spi_slave_poll_result", "uart_send_break", "uart_poll_event", "uart_read (drain)" };
    static const int fam[7] = { F4_I2C, F4_I2C, F4_SPI, F4_SPI, F4_UART, F4_UART, F4_UART };
    uint8_t b[16] = {0};
    for (int op = 0; op < 7; op++) {
        l4_reset(); g_current = A;
        slave_up(fam[op]);
        if (op == 3) wrap_spi_slave_arm(1, b, 4, 4);                 /* poll_result needs something armed to get past the snapshot */
        if (op == 5 || op == 6) fq_push(1, UART_BREAK);                          /* a mutant that skipped the re-check would return this event */
        if (op == 1) { memcpy(g_i2_rx, b, 4); g_i2_rx_n = 4; }
        int q0 = g_sl_queue_n, g0 = g_sl_get_n;
        SemaphoreHandle_t lk = fam[op] == F4_I2C ? s_i2c_lock[0] : fam[op] == F4_SPI ? s_spi_lock[1] : s_uart_lock[1];
        xSemaphoreTake(lk, 0);
        g_rl4_op = op; g_rl4_rc = 99;
        pthread_t t; pthread_create(&t, NULL, rl4_th, NULL);
        usleep(50000);
        espm_registry_bus_release(F4_TYPE[fam[op]], F4_IDX[fam[op]]);   /* the bus is lost while the thread waits for the lock */
        xSemaphoreGive(lk);
        pthread_join(t, NULL);
        bool untouched = g_i2_tx_n == 0 && g_i2_rx_n == (op == 1 ? 4 : 0) && g_sl_queue_n == q0 && g_sl_get_n == g0 && g_u_brk_n == 0 &&
                         ((op != 5 && op != 6) || fq_left(1) == 1);
        char m[160]; snprintf(m, sizeof m, "%s waiting on the lock re-checks possession after it: -EPERM, nothing touched", nm[op]);
        CHECK(m, g_rl4_rc == -EPERM && untouched);
    }
    /* spi_slave_poll_result: the SECOND lock (after the wait) re-checks too */
    l4_reset(); g_current = A; slave_up(F4_SPI); wrap_spi_slave_arm(1, b, 4, 4);
    sl_frame(b, 4, 0); g_sl_get_hook = release_a_lost_bus_hook;
    size_t ol = 55; uint8_t rx[8];
    int rc = wrap_spi_slave_poll_result(1, rx, 4, &ol, 5);
    CHECK("spi_slave_poll_result: bus lost DURING the wait -> -EPERM, *out_len untouched, rx untouched",
          rc == -EPERM && ol == 55 && g_uaf == 0);
    CHECK("... the bounce stays allocated for the next teardown (not freed under a possibly live DMA)", s_spis[1].dma_tx != NULL && s_spis[1].dma_rx != NULL);
    g_sl_get_hook = NULL;
}

/* ─ SLAVE-LEAK ─ nothing these blocks allocate stays allocated across a normal cycle ─
 * (mutation pass: the old test declared g_live and never touched it; it checked pointers and g_uaf only, so a
 * bounce or tmp buffer that is never freed - arm failure, poll_result, timeout - passed. The fake heap is libc malloc:
 * mallinfo2().uordblks is the live byte count, measured around a warmed-up loop.) */
#include <malloc.h>
static size_t live_bytes(void) { return mallinfo2().uordblks; }
static void l4_cycle_once(int i, const uint8_t *tx, uint8_t *rx)
{
    size_t ol = 0;
    wrap_spi_slave_arm(1, tx, 8, 8);
    sl_frame(tx, i % 9, 0);
    wrap_spi_slave_poll_result(1, rx, 8, &ol, 5);                 /* complete frame, 0 */
    wrap_spi_slave_arm(1, tx, 8, 8);
    sl_frame(tx, 12, 0);
    wrap_spi_slave_poll_result(1, rx, 8, &ol, 5);                 /* -EOVERFLOW */
    wrap_spi_slave_arm(1, tx, 8, 8);
    sl_frame(tx, 1, 5);
    wrap_spi_slave_poll_result(1, rx, 8, &ol, 5);                 /* -EPROTO */
    wrap_spi_slave_arm(1, tx, 8, 8);
    wrap_spi_slave_poll_result(1, rx, 7, &ol, 0);                 /* -EINVAL, nothing consumed */
    wrap_spi_slave_poll_result(1, rx, 8, &ol, 0);                 /* -ETIMEDOUT, still armed */
    sl_frame(tx, 8, 0);
    wrap_spi_slave_poll_result(1, rx, 8, &ol, 5);                 /* now consumed */
    g_sl_queue_rc = ESP_FAIL; wrap_spi_slave_arm(1, tx, 8, 8); g_sl_queue_rc = ESP_OK;   /* -EIO: bounce never queued */
    wrap_spi_slave_arm(1, NULL, 0, 0);                            /* -EINVAL */
}
static void t4_cycle(void)
{
    printf("[l4-cycle] arm / poll_result cycles do not leak or double free\n");
    uint8_t tx[16] = {0}, rx[16]; size_t ol;
    l4_reset(); wrap_spi_slave_init(1, P1, P2, P3, P4, 0);
    int ok = 1;
    for (int i = 0; i < 50 && ok; i++) {
        ok &= wrap_spi_slave_arm(1, tx, 8, 8) == 0;
        sl_frame(tx, i % 9, 0);
        int rc = wrap_spi_slave_poll_result(1, rx, 8, &ol, 5);
        ok &= rc == 0 && ol == (size_t)(i % 9);
        ok &= s_spis[1].dma_tx == NULL && s_spis[1].dma_rx == NULL && s_spis[1].phase == ESPM_SPIS_IDLE;
    }
    CHECK("50 arm/poll cycles: always back to IDLE with no bounce held, no UAF", ok && g_uaf == 0);
    for (int i = 0; i < 20; i++) l4_cycle_once(i, tx, rx);          /* warm-up: allocator arenas settle */
    size_t b0 = live_bytes();
    for (int i = 0; i < 200; i++) l4_cycle_once(i, tx, rx);
    size_t b1 = live_bytes();
    CHECK("SLAVE-LEAK: 200 mixed cycles (ok, overflow, protocol, refused, timeout, driver failure) leave the heap where it was",
          b1 == b0 && g_uaf == 0);
    if (b1 != b0) fprintf(stderr, "LEAK: %zd bytes live after the loop\n", (ssize_t)(b1 - b0));
    /* the instrument is alive: a deliberate leak IS seen */
    { size_t c0 = live_bytes(); void *leak = malloc(4096); size_t c1 = live_bytes();
      CHECK("fake hardening: the live-byte counter sees a 4096-byte leak", c1 >= c0 + 4096); free(leak); }
}

/* ─ two pollers on one host: the second is refused, tmp is never overrun ─
 * The "other task" runs INSIDE the first poller's unlocked wait (g_sl_get_hook), which is exactly
 * the window of the race, but deterministically: it polls, then re-arms with a LARGER capacity.
 * Without the polling flag it succeeds, and the first poller then copies the big frame into a tmp
 * and a module buffer sized for the small one (canary behind rx catches it). */
static int g_m1_poll_rc, g_m1_arm_rc, g_m1_busy;
static void m1_other_task(void)
{
    uint8_t big[64] = {0}, r2[64]; size_t o2 = 0;
    g_sl_get_hook = NULL;                                  /* no recursion */
    g_m1_poll_rc = wrap_spi_slave_poll_result(1, r2, sizeof r2, &o2, 0);
    g_m1_arm_rc  = wrap_spi_slave_arm(1, big, 0, 64);
    if (g_m1_arm_rc == 0) { memset(big, 0x5A, sizeof big); sl_frame(big, 64, 0); }
    g_m1_busy = (g_m1_poll_rc == -EBUSY);
}
static void t4_m1(void)
{
    printf("[l4-m1] concurrent poll_result: serialised, no overrun\n");
    uint8_t b[8] = {1,2,3,4,5,6,7,8};
    struct { uint8_t rx[8]; uint8_t canary[64]; } buf;
    l4_reset(); g_current = A; slave_up(F4_SPI);
    CHECK("m1: arm (rx cap 8)", wrap_spi_slave_arm(1, b, 4, 8) == 0);
    sl_frame(b, 8, 0);
    memset(&buf, 0xC7, sizeof buf);
    size_t ol = 0;
    g_m1_poll_rc = 99; g_m1_arm_rc = 99; g_m1_busy = 0;
    g_sl_get_hook = m1_other_task;
    int rc = wrap_spi_slave_poll_result(1, buf.rx, sizeof buf.rx, &ol, 5);
    g_sl_get_hook = NULL;
    bool canary = true;
    for (size_t i = 0; i < sizeof buf.canary; i++) canary &= buf.canary[i] == 0xC7;
    CHECK("m1: the 2nd poller (inside the 1st's wait) gets -EBUSY", g_m1_busy);
    CHECK("m1: ...and so cannot re-arm a larger capacity under the 1st (-EBUSY)", g_m1_arm_rc == -EBUSY);
    CHECK("m1: nothing written past the module's rx_max (canary intact)", canary);
    CHECK("m1: the 1st poller completes normally with its own frame", rc == 0 && ol == 8 && memcmp(buf.rx, b, 8) == 0);
    CHECK("m1: polling flag cleared at the end: next arm/poll works",
          wrap_spi_slave_arm(1, b, 4, 8) == 0 && (sl_frame(b, 8, 0), wrap_spi_slave_poll_result(1, buf.rx, 8, &ol, 5)) == 0);
    /* every exit path clears the flag: timeout, then a poll that works */
    l4_reset(); g_current = A; slave_up(F4_SPI); wrap_spi_slave_arm(1, b, 4, 8);
    CHECK("m1: timeout leaves the transaction armed", wrap_spi_slave_poll_result(1, buf.rx, 8, &ol, 5) == -ETIMEDOUT);
    sl_frame(b, 8, 0);
    CHECK("m1: ...and the flag is clear: the retry is not -EBUSY", wrap_spi_slave_poll_result(1, buf.rx, 8, &ol, 5) == 0);
}

static void test_slave_roles(void)
{
    printf("[slave-roles] I2C slave / SPI slave / UART framing (target %s)\n", TARGET_NAME);
    int used[5];
    used[0] = P1 = free_pin(used, 0);
    used[1] = P2 = free_pin(used, 1);
    used[2] = P3 = free_pin(used, 2);
    used[3] = P4 = free_pin(used, 3);
    used[4] = P5 = free_pin(used, 4);
    CHECK("5 distinct usable pins", P1 >= 0 && P5 >= 0);
    t4_form();
    t4_pins();
    t4_errno_i2c();
    t4_errno_spi();
    t4_spi_miso();
    t4_spi_ovf();
    t4_uart();
    t4_role();
    t4_poss();
    t4_relock();
    t4_h1();
    t4_t2();
    t4_d6();
    t4_cycle();
    t4_m1();
    CHECK("no semaphore use after a memset over the whole group", g_sem_bad == 0);
    CHECK("no queue misuse over the whole group", g_l4_misuse == 0);
}
