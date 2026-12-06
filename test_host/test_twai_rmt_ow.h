/* SPDX-License-Identifier: MIT */
/*
 * TWAI / RMT / 1-Wire. The TWAI, RMT and 1-Wire blocks of
 * src/espm_syscall.c (and the espm_bus_driver_delete dispatch) are EXTRACTED
 * between their *-CORE markers by run.sh, not re-implemented, and compiled
 * against the fake drivers below. Ownership runs through the REAL registry and
 * the REAL espm_hwguard.h. The expected tables (controllers, slots, lines,
 * input-only pins, ROM CRCs) are written out independently of the code under
 * test, so a wrong table turns the test red.
 * NOT proven here, not verified on hardware: real CAN frames with a transceiver, the RX
 * symbol decoding of 1-Wire against a real slave or an analyser (the bus below
 * is a MODEL written from the Dallas timings), rmt_receive beyond the channel
 * memory, twai_stop on a non-empty TX queue.
 */
#define ESPM_TWAI_LOCK_MS           200u
#define ESPM_TWAI_TEARDOWN_LOCK_MS  300u
#define ESPM_RMT_LOCK_MS            200u
#define ESPM_RMT_TEARDOWN_LOCK_MS   300u
#define ESPM_OW_LOCK_MS             200u
#define ESPM_OW_TEARDOWN_LOCK_MS    300u
#include "twai_rmt_ow_stub.h"

/* ── uart / i2c fakes: the functions live in test_slave_roles.h (they grew event queues,
 * roles and rings); the counters stay here, the TWAI/RMT/1-Wire tests read them ── */
#include "slave_roles_stub.h"
static int g_uart_inst[8], g_uart_del, g_i2c_del;

/* ── gpio / timer ── */
static int g_gpio_level = 1;
static int64_t g_now_us, g_now_step;
int gpio_get_level(gpio_num_t p) { (void)p; return g_gpio_level; }
int64_t esp_timer_get_time(void) { g_now_us += g_now_step; return g_now_us; }

/* ── TWAI fake ── */
struct twai_obj_t { int ctl; twai_state_t st; };
static struct twai_obj_t g_tw[2];
static bool g_tw_inst[2];
static int g_tw_n_install, g_tw_n_uninst, g_tw_n_start, g_tw_n_stop, g_tw_n_tx, g_tw_n_rx, g_tw_n_recov;
static esp_err_t g_tw_install_rc, g_tw_start_rc, g_tw_uninst_rc, g_tw_tx_rc, g_tw_rx_rc;
static int g_tw_tx_timeout_any;
static int g_tw_busoff_after, g_tw_txq_full, g_tw_rx_avail, g_tw_recov_polls = 3, g_tw_polls_left;
static twai_message_t g_tw_rx_msg, g_tw_last_tx;
static twai_timing_config_t g_tw_last_timing;
static twai_general_config_t g_tw_last_gen;
static uint32_t g_tw_tx_err, g_tw_rx_err;

esp_err_t twai_driver_install_v2(const twai_general_config_t *g, const twai_timing_config_t *t, const twai_filter_config_t *f, twai_handle_t *h)
{
    (void)f;
    if (g_tw_install_rc != ESP_OK) return g_tw_install_rc;
    if (g->controller_id < 0 || g->controller_id > 1 || g_tw_inst[g->controller_id]) return ESP_ERR_INVALID_STATE;
    g_tw_n_install++; g_tw_inst[g->controller_id] = true;
    g_tw_last_timing = *t; g_tw_last_gen = *g;
    g_tw[g->controller_id].ctl = g->controller_id; g_tw[g->controller_id].st = TWAI_STATE_STOPPED;
    *h = &g_tw[g->controller_id];
    return ESP_OK;
}
esp_err_t twai_driver_uninstall_v2(twai_handle_t h)
{
    if (g_tw_uninst_rc != ESP_OK) return g_tw_uninst_rc;
    /* as twai.c:506-520: only STOPPED or BUS_OFF may be uninstalled */
    if (h->st != TWAI_STATE_STOPPED && h->st != TWAI_STATE_BUS_OFF) return ESP_ERR_INVALID_STATE;
    g_tw_n_uninst++; g_tw_inst[h->ctl] = false;
    return ESP_OK;
}
esp_err_t twai_start_v2(twai_handle_t h)
{
    g_tw_n_start++;
    if (g_tw_start_rc != ESP_OK) return g_tw_start_rc;
    if (h->st != TWAI_STATE_STOPPED) return ESP_ERR_INVALID_STATE;
    h->st = TWAI_STATE_RUNNING; return ESP_OK;
}
esp_err_t twai_stop_v2(twai_handle_t h)
{
    g_tw_n_stop++;
    if (h->st != TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE;
    h->st = TWAI_STATE_STOPPED; return ESP_OK;
}
esp_err_t twai_transmit_v2(twai_handle_t h, const twai_message_t *m, TickType_t t)
{
    (void)t;
    if (g_tw_tx_rc != ESP_OK) return g_tw_tx_rc;
    if (g_tw_tx_timeout_any) return ESP_ERR_TIMEOUT;   /* a node off the bus never drains its TX queue: the wait just expires */
    if (h->st != TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE;
    if (g_tw_txq_full) return ESP_ERR_TIMEOUT;
    g_tw_n_tx++; g_tw_last_tx = *m; g_tw_tx_err += 8;
    if (g_tw_busoff_after && g_tw_n_tx >= g_tw_busoff_after) h->st = TWAI_STATE_BUS_OFF;
    return ESP_OK;
}
esp_err_t twai_receive_v2(twai_handle_t h, twai_message_t *m, TickType_t t)
{
    (void)h; (void)t; g_tw_n_rx++;
    if (g_tw_rx_rc != ESP_OK) return g_tw_rx_rc;
    if (g_tw_rx_avail) { g_tw_rx_avail--; *m = g_tw_rx_msg; return ESP_OK; }
    return ESP_ERR_TIMEOUT;
}
esp_err_t twai_initiate_recovery_v2(twai_handle_t h)
{
    if (h->st != TWAI_STATE_BUS_OFF) return ESP_ERR_INVALID_STATE;
    g_tw_n_recov++; h->st = TWAI_STATE_RECOVERING; g_tw_polls_left = g_tw_recov_polls; return ESP_OK;
}
esp_err_t twai_get_status_info_v2(twai_handle_t h, twai_status_info_t *s)
{
    if (h->st == TWAI_STATE_RECOVERING && --g_tw_polls_left <= 0) h->st = TWAI_STATE_STOPPED;
    memset(s, 0, sizeof(*s)); s->state = h->st; s->tx_error_counter = g_tw_tx_err; s->rx_error_counter = g_tw_rx_err;
    return ESP_OK;
}

/* ── RMT fake ── */
struct rmt_channel_t { int used, kind, gpio; bool en, od, lb, armed; void *buf; size_t buf_bytes; rmt_rx_done_callback_t cb; void *ud; uint32_t res; };
struct rmt_encoder_t { int used; };
static struct rmt_channel_t g_rc[16];
static struct rmt_encoder_t g_enc[16];
static int g_rmt_pool = 8;
static int g_rmt_n_new, g_rmt_n_del, g_rmt_n_dis, g_rmt_n_en, g_rmt_n_encnew, g_rmt_n_encdel, g_rmt_n_tx, g_rmt_n_rx, g_rmt_n_wait;
static esp_err_t g_rmt_new_rc, g_rmt_del_rc, g_rmt_dis_rc, g_rmt_en_rc;
static int g_rmt_del_tx_only;   /* g_rmt_del_rc applies to TX channels only (kind 0) */
static struct rmt_channel_t *g_tx_busy; static const void *g_tx_buf; static int g_tx_stall;
static uint32_t g_tx_train[300]; static int g_tx_ntrain; static uint32_t g_tx_eot;
static int g_rx_mode;                     /* 0: deliver g_rx_train at rmt_receive, 1: stay silent, 2: 1-Wire model delivers */
static uint32_t g_rx_train[300]; static int g_rx_ntrain, g_rx_last = 1;
static uint32_t g_rx_min_ns, g_rx_max_ns;
static int g_last_tx_depth, g_last_tx_od, g_last_tx_lb;
static size_t g_last_mem_syms;
static void ow_model_run(struct rmt_channel_t *tx);

static esp_err_t rc_new(int kind, int gpio, uint32_t res, size_t mem, struct rmt_channel_t **out)
{
    if (g_rmt_new_rc != ESP_OK) return g_rmt_new_rc;
    if (g_rmt_pool <= 0) return ESP_ERR_NOT_FOUND;
    for (int i = 0; i < 16; i++) if (!g_rc[i].used) {
        memset(&g_rc[i], 0, sizeof(g_rc[i]));
        g_rc[i].used = 1; g_rc[i].kind = kind; g_rc[i].gpio = gpio; g_rc[i].res = res;
        g_rmt_pool--; g_rmt_n_new++; g_last_mem_syms = mem; *out = &g_rc[i]; return ESP_OK;
    }
    return ESP_ERR_NO_MEM;
}
esp_err_t rmt_new_tx_channel(const rmt_tx_channel_config_t *c, rmt_channel_handle_t *h)
{
    struct rmt_channel_t *ch;
    esp_err_t e = rc_new(0, c->gpio_num, c->resolution_hz, c->mem_block_symbols, &ch);
    if (e != ESP_OK) return e;
    ch->od = c->flags.io_od_mode; ch->lb = c->flags.io_loop_back;
    g_last_tx_depth = (int)c->trans_queue_depth; g_last_tx_od = ch->od; g_last_tx_lb = ch->lb;
    *h = ch; return ESP_OK;
}
esp_err_t rmt_new_rx_channel(const rmt_rx_channel_config_t *c, rmt_channel_handle_t *h)
{
    struct rmt_channel_t *ch;
    esp_err_t e = rc_new(1, c->gpio_num, c->resolution_hz, c->mem_block_symbols, &ch);
    if (e != ESP_OK) return e;
    *h = ch; return ESP_OK;
}
esp_err_t rmt_new_copy_encoder(const rmt_copy_encoder_config_t *c, rmt_encoder_handle_t *e)
{
    (void)c;
    for (int i = 0; i < 16; i++) if (!g_enc[i].used) { g_enc[i].used = 1; g_rmt_n_encnew++; *e = &g_enc[i]; return ESP_OK; }
    return ESP_ERR_NO_MEM;
}
esp_err_t rmt_del_encoder(rmt_encoder_handle_t e) { e->used = 0; g_rmt_n_encdel++; return ESP_OK; }
esp_err_t rmt_enable(rmt_channel_handle_t h) { g_rmt_n_en++; if (g_rmt_en_rc != ESP_OK) return g_rmt_en_rc; if (h->en) return ESP_ERR_INVALID_STATE; h->en = true; return ESP_OK; }
esp_err_t rmt_disable(rmt_channel_handle_t h)
{
    g_rmt_n_dis++;
    if (g_rmt_dis_rc != ESP_OK) return g_rmt_dis_rc;
    if (!h->en) return ESP_ERR_INVALID_STATE;
    h->en = false;
    if (h->armed) { h->armed = false; owned_del(h->buf); }
    if (g_tx_busy == h) { owned_del(g_tx_buf); g_tx_busy = NULL; }   /* a disable aborts the train in flight */
    return ESP_OK;
}
esp_err_t rmt_del_channel(rmt_channel_handle_t h)
{
    if (g_rmt_del_rc != ESP_OK && (!g_rmt_del_tx_only || h->kind == 0)) return g_rmt_del_rc;
    if (h->en) return ESP_ERR_INVALID_STATE;    /* the IDF wants it disabled first */
    h->used = 0; g_rmt_pool++; g_rmt_n_del++; return ESP_OK;
}
esp_err_t rmt_transmit(rmt_channel_handle_t h, rmt_encoder_handle_t e, const void *p, size_t n, const rmt_transmit_config_t *c)
{
    (void)e; g_rmt_n_tx++;
    if (!h->en) return ESP_ERR_INVALID_STATE;
    if (g_tx_busy) return ESP_ERR_INVALID_STATE;
    g_tx_busy = h; g_tx_buf = p; owned_add(p);       /* the driver reads it AFTER we return */
    g_tx_ntrain = (int)(n / 4); memcpy(g_tx_train, p, n); g_tx_eot = c->flags.eot_level;
    if (g_rx_mode == 2 && h->od) ow_model_run(h);
    return ESP_OK;
}
esp_err_t rmt_tx_wait_all_done(rmt_channel_handle_t h, int ms)
{
    (void)h; (void)ms; g_rmt_n_wait++;
    if (!g_tx_busy) return ESP_OK;
    if (g_tx_stall) return ESP_ERR_TIMEOUT;           /* the train stays in flight */
    owned_del(g_tx_buf); g_tx_busy = NULL; return ESP_OK;
}
static void rx_deliver(struct rmt_channel_t *h, const uint32_t *w, int n, int last)
{
    size_t max = h->buf_bytes / 4;
    size_t k = (size_t)n > max ? max : (size_t)n;     /* the hardware stops at the buffer end */
    memcpy(h->buf, w, k * 4);
    rmt_rx_done_event_data_t ev = { .received_symbols = h->buf, .num_symbols = k };
    ev.flags.is_last = last ? 1 : 0;
    h->armed = false; owned_del(h->buf);
    if (h->cb) h->cb(h, &ev, h->ud);
}
esp_err_t rmt_receive(rmt_channel_handle_t h, void *buf, size_t n, const rmt_receive_config_t *c)
{
    g_rmt_n_rx++; g_rx_min_ns = c->signal_range_min_ns; g_rx_max_ns = c->signal_range_max_ns;
    if (!h->en) return ESP_ERR_INVALID_STATE;
    if (h->armed) return ESP_ERR_INVALID_STATE;
    h->buf = buf; h->buf_bytes = n;
    if (g_rx_mode == 0) { owned_add(buf); h->armed = true; rx_deliver(h, g_rx_train, g_rx_ntrain, g_rx_last); return ESP_OK; }
    h->armed = true; owned_add(buf);
    return ESP_OK;
}
esp_err_t rmt_rx_register_event_callbacks(rmt_channel_handle_t h, const rmt_rx_event_callbacks_t *cbs, void *ud)
{ h->cb = cbs->on_recv_done; h->ud = ud; return ESP_OK; }

/* ── the 1-Wire bus MODEL (Dallas timings), driven by the TX train ── */
#define X_WORD(d0, l0, d1, l1) ((uint32_t)(d0) | ((uint32_t)(l0) << 15) | ((uint32_t)(d1) << 16) | ((uint32_t)(l1) << 31))
static int g_ow_present, g_ow_nrom, g_ow_level_after = -1, g_ow_rx_silent, g_ow_rd_n;
static uint8_t g_ow_rom[8][8], g_ow_rd[16];
enum { OWS_IDLE, OWS_CMD, OWS_SEARCH, OWS_READ };
static struct { int st, nbits, cmd, bitpos, phase, act[8], ri, rb; } g_ows;
static uint32_t ow_rx[80]; static int ow_rx_n;
static void ow_push(int d0, int d1) { ow_rx[ow_rx_n++] = X_WORD(d0, 0, d1, 1); }
static int rom_bit(int r, int p) { return (g_ow_rom[r][p / 8] >> (p % 8)) & 1; }
static void ow_slave_bit(int bit, int d0, int d1)   /* a slave that sends 0 holds the line low */
{ if (bit) ow_push(d0, d1); else ow_push(40, 30); }
static void ow_model_run(struct rmt_channel_t *tx)
{
    ow_rx_n = 0;
    for (int i = 0; i < g_tx_ntrain; i++) {
        uint32_t w = g_tx_train[i];
        int d0 = (int)(w & 0x7FFF), d1 = (int)((w >> 16) & 0x7FFF);
        if (d0 >= 400) {                                    /* reset */
            g_ows.st = OWS_CMD; g_ows.nbits = g_ows.cmd = 0;
            for (int r = 0; r < 8; r++) g_ows.act[r] = r < g_ow_nrom;
            if (g_ow_present) { ow_push(d0, 40); ow_push(120, 200); } else ow_push(d0, 0);
            continue;
        }
        switch (g_ows.st) {
        case OWS_CMD: {
            g_ows.cmd |= (d0 <= 15 ? 1 : 0) << g_ows.nbits; g_ows.nbits++; ow_push(d0, d1);
            if (g_ows.nbits == 8) {
                if (g_ows.cmd == 0xF0) { g_ows.st = OWS_SEARCH; g_ows.bitpos = g_ows.phase = 0; }
                else if (g_ows.cmd == 0xBE) { g_ows.st = OWS_READ; g_ows.ri = g_ows.rb = 0; }
                else g_ows.st = OWS_IDLE;
            }
            break; }
        case OWS_SEARCH:
            if (g_ows.phase < 2) {
                int v = 1;
                for (int r = 0; r < 8; r++) if (g_ows.act[r]) { int b = rom_bit(r, g_ows.bitpos); v &= g_ows.phase == 0 ? b : !b; }
                ow_slave_bit(v, d0, d1); g_ows.phase++;
            } else {
                int dir = d0 <= 15;
                for (int r = 0; r < 8; r++) if (g_ows.act[r] && rom_bit(r, g_ows.bitpos) != dir) g_ows.act[r] = 0;
                ow_push(d0, d1); g_ows.phase = 0;
                if (++g_ows.bitpos == 64) g_ows.st = OWS_IDLE;
            }
            break;
        case OWS_READ: {
            int b = g_ows.ri < g_ow_rd_n ? (g_ow_rd[g_ows.ri] >> g_ows.rb) & 1 : 1;
            if (++g_ows.rb == 8) { g_ows.rb = 0; g_ows.ri++; }
            ow_slave_bit(b, d0, d1); break; }
        default: ow_push(d0, d1);
        }
    }
    if (g_ow_level_after >= 0) g_gpio_level = g_ow_level_after;
    if (g_ow_rx_silent) return;
    for (int i = 0; i < 16; i++)
        if (g_rc[i].used && g_rc[i].kind == 1 && g_rc[i].gpio == tx->gpio && g_rc[i].armed) { rx_deliver(&g_rc[i], ow_rx, ow_rx_n, 1); break; }
}

#include TWAI_CORE_INC
#include RMT_CORE_INC
#include OW_CORE_INC
/* The REAL espm_bus_driver_delete, under another name (the registry tests use
 * their own counting stub of it, see test_hw_guard.c). */
#define espm_bus_driver_delete real_bus_driver_delete
#include DRVDEL_CORE_INC
#undef espm_bus_driver_delete

/* ── harness ── */
static void l3_reset(void)
{
    reset_registry();
    memset(g_tw, 0, sizeof(g_tw)); memset(g_tw_inst, 0, sizeof(g_tw_inst));
    g_tw_n_install = g_tw_n_uninst = g_tw_n_start = g_tw_n_stop = g_tw_n_tx = g_tw_n_rx = g_tw_n_recov = 0;
    g_tw_install_rc = g_tw_start_rc = g_tw_uninst_rc = g_tw_tx_rc = ESP_OK;
    g_tw_busoff_after = g_tw_txq_full = g_tw_rx_avail = 0; g_tw_recov_polls = 3; g_tw_polls_left = 0;
    g_tw_tx_err = g_tw_rx_err = 0;
    memset(&g_tw_rx_msg, 0, sizeof(g_tw_rx_msg)); memset(&g_tw_last_tx, 0, sizeof(g_tw_last_tx));
    memset(g_rc, 0, sizeof(g_rc)); memset(g_enc, 0, sizeof(g_enc));
    g_rmt_pool = 8;
    g_rmt_n_new = g_rmt_n_del = g_rmt_n_dis = g_rmt_n_en = g_rmt_n_encnew = g_rmt_n_encdel = g_rmt_n_tx = g_rmt_n_rx = g_rmt_n_wait = 0;
    g_rmt_new_rc = g_rmt_del_rc = g_rmt_dis_rc = g_rmt_en_rc = ESP_OK; g_rmt_del_tx_only = 0;
    g_tx_busy = NULL; g_tx_buf = NULL; g_tx_stall = 0; g_tx_ntrain = 0; g_rx_mode = 0; g_rx_ntrain = 0; g_rx_last = 1;
    g_gpio_level = 1; g_now_us = 0; g_now_step = 0;
    g_ow_present = g_ow_nrom = g_ow_rx_silent = g_ow_rd_n = 0; g_ow_level_after = -1;
    memset(&g_ows, 0, sizeof(g_ows));
    memset(g_owned, 0, sizeof(g_owned)); g_uaf = 0; g_free_hook = NULL;
    memset(g_uart_inst, 0, sizeof(g_uart_inst)); g_uart_del = g_i2c_del = 0;
    memset(s_twai, 0, sizeof(s_twai)); memset(s_rmt_tx, 0, sizeof(s_rmt_tx));
    memset(s_rmt_rx, 0, sizeof(s_rmt_rx)); memset(s_ow, 0, sizeof(s_ow));
    twai_locks_init(); rmt_locks_init(); ow_locks_init();
    for (int i = 0; i < ESPM_TWAI_CONTROLLERS; i++) {   /* a previous test may leave a lock held */
        if (xSemaphoreTake(s_twai_txl[i], 0)) xSemaphoreGive(s_twai_txl[i]);
        if (xSemaphoreTake(s_twai_rxl[i], 0)) xSemaphoreGive(s_twai_rxl[i]);
    }
    for (int i = 0; i < ESPM_RMT_TX_SLOTS; i++) if (xSemaphoreTake(s_rmt_txl[i], 0)) xSemaphoreGive(s_rmt_txl[i]);
    for (int i = 0; i < ESPM_RMT_RX_SLOTS; i++) if (xSemaphoreTake(s_rmt_rxl[i], 0)) xSemaphoreGive(s_rmt_rxl[i]);
    for (int i = 0; i < ESPM_ONEWIRE_LINES; i++) if (xSemaphoreTake(s_ow_lock[i], 0)) xSemaphoreGive(s_ow_lock[i]);
}

/* Independent expectation tables */
#if CONFIG_IDF_TARGET_ESP32
  enum { X_TWAI_N = 1, X_RMT_TX_N = 8, X_RMT_RX_N = 8, X_OW_N = 4 };
#elif CONFIG_IDF_TARGET_ESP32S3
  enum { X_TWAI_N = 1, X_RMT_TX_N = 4, X_RMT_RX_N = 4, X_OW_N = 4 };
#elif CONFIG_IDF_TARGET_ESP32S2
  enum { X_TWAI_N = 1, X_RMT_TX_N = 4, X_RMT_RX_N = 4, X_OW_N = 2 };
#elif CONFIG_IDF_TARGET_ESP32C3
  enum { X_TWAI_N = 1, X_RMT_TX_N = 2, X_RMT_RX_N = 2, X_OW_N = 2 };
#elif CONFIG_IDF_TARGET_ESP32C6
  enum { X_TWAI_N = 2, X_RMT_TX_N = 2, X_RMT_RX_N = 2, X_OW_N = 2 };
#endif
static bool x_input_only(int p)
{
#if CONFIG_IDF_TARGET_ESP32
    return p >= 34 && p <= 39;
#elif CONFIG_IDF_TARGET_ESP32S2
    return p == 46;
#else
    (void)p; return false;
#endif
}
static bool x_forb(int p)
{
    for (int k = 0; k < (int)(sizeof(FORBIDDEN) / sizeof(FORBIDDEN[0])); k++) if (FORBIDDEN[k] == p) return true;
    return false;
}

static int P1, P2, P3, P4;     /* four distinct usable pins */
enum { F_TWAI, F_RMT_TX, F_RMT_RX, F_OW, F_N };
static const int F_TYPE[F_N] = { ESPM_BUS_TWAI, ESPM_BUS_RMT_TX, ESPM_BUS_RMT_RX, ESPM_BUS_ONEWIRE };
static const char *F_NAME[F_N] = { "twai", "rmt_tx", "rmt_rx", "onewire" };
static int fam_init(int f)
{
    switch (f) {
    case F_TWAI:   return wrap_twai_init(0, P1, P2, 500000);
    case F_RMT_TX: return wrap_rmt_tx_init(0, P1, 1000000);
    case F_RMT_RX: return wrap_rmt_rx_init(0, P1, 1000000, 1000, 20000000);
    default:       return wrap_onewire_init(0, P1);
    }
}
/* Every transfer syscall of family f, on index 0: are ALL of them `want`? */
static bool fam_io_all(int f, int want)
{
    uint8_t d[16] = {0}; uint32_t u = 0; size_t n = 4; int st = 0; bool b = false;
    espm_rmt_symbol_t sym[1] = {{10, 1, 10, 0}}; uint8_t roms[8];
    switch (f) {
    case F_TWAI:
        return wrap_twai_send(0, 1, d, 1, false, false, 0) == want &&
               wrap_twai_recv(0, &u, d, &n, &b, &b, 0) == want &&
               wrap_twai_get_status(0, &st, &u, &u) == want && wrap_twai_recover(0) == want;
    case F_RMT_TX: return wrap_rmt_tx_symbols(0, sym, 1, 10) == want;
    case F_RMT_RX: return wrap_rmt_rx_symbols(0, sym, &n, 10) == want;
    default:
        return wrap_onewire_reset(0) == want && wrap_onewire_write_byte(0, 1) == want &&
               wrap_onewire_read_byte(0) == want && wrap_onewire_search_rom(0, roms, 1) == want;
    }
}
/* Independent Dallas CRC-8, table built from the polynomial (x^8+x^5+x^4+1, reflected 0x8C) */
static uint8_t g_crc_tab[256];
static void crc_tab_init(void)
{
    for (int i = 0; i < 256; i++) { uint8_t c = (uint8_t)i; for (int k = 0; k < 8; k++) c = (c & 1) ? (uint8_t)((c >> 1) ^ 0x8C) : (uint8_t)(c >> 1); g_crc_tab[i] = c; }
}
static uint8_t tcrc(const uint8_t *d, int n) { uint8_t c = 0; while (n--) c = g_crc_tab[c ^ *d++]; return c; }
static void mk_rom(int r, uint8_t fam, uint8_t a, uint8_t b)
{
    uint8_t *R = g_ow_rom[r]; R[0] = fam; R[1] = a; R[2] = b; R[3] = 0x11 * (r + 1); R[4] = 0x22; R[5] = 0x33; R[6] = (uint8_t)r; R[7] = tcrc(R, 7);
}
static void ow_up(void) { g_rx_mode = 2; g_ow_present = 1; }

/* ─ TWAI-RMT-OW-FORM ─ */
static void t3_form(void)
{
    printf("[twai-rmt-ow-form] the 14 TWAI/RMT/1-Wire slots keep their place (ESPM_API_VERSION %d)\n", ESPM_API_VERSION);
    const size_t W = sizeof(void *);
    CHECK("ESPM_API_VERSION is 2 (tunnel seal syscalls appended)", ESPM_API_VERSION == 2);
    CHECK("twai_init is right after adc_read_mv", offsetof(espm_sys_t, twai_init) == offsetof(espm_sys_t, adc_read_mv) + W);
    CHECK("the 14 slots are contiguous up to i2c_slave_init",
          offsetof(espm_sys_t, i2c_slave_init) == offsetof(espm_sys_t, twai_init) + 14 * W);
    size_t o = offsetof(espm_sys_t, twai_init);
    CHECK("order: twai x5", offsetof(espm_sys_t, twai_send) == o + W && offsetof(espm_sys_t, twai_recv) == o + 2 * W &&
          offsetof(espm_sys_t, twai_get_status) == o + 3 * W && offsetof(espm_sys_t, twai_recover) == o + 4 * W);
    CHECK("order: rmt x4", offsetof(espm_sys_t, rmt_tx_init) == o + 5 * W && offsetof(espm_sys_t, rmt_tx_symbols) == o + 6 * W &&
          offsetof(espm_sys_t, rmt_rx_init) == o + 7 * W && offsetof(espm_sys_t, rmt_rx_symbols) == o + 8 * W);
    CHECK("order: onewire x5", offsetof(espm_sys_t, onewire_init) == o + 9 * W && offsetof(espm_sys_t, onewire_reset) == o + 10 * W &&
          offsetof(espm_sys_t, onewire_write_byte) == o + 11 * W && offsetof(espm_sys_t, onewire_read_byte) == o + 12 * W &&
          offsetof(espm_sys_t, onewire_search_rom) == o + 13 * W);
    CHECK("bus types appended after ADC in the agreed order (TWAI/RMT/1-Wire part)",
          ESPM_BUS_ADC == 3 && ESPM_BUS_TWAI == 4 && ESPM_BUS_RMT_TX == 5 && ESPM_BUS_RMT_RX == 6 && ESPM_BUS_ONEWIRE == 7 &&
          ESPM_BUS_TYPE_COUNT >= 8);   /* the DAC/PWM/PCNT family appends three more: see dac-pwm-pcnt-form */
    CHECK("resource bits 8 and 9", ESPM_RES_TWAI == (1u << 8) && ESPM_RES_RMT == (1u << 9));
    CHECK("ESPM_TWAI_STATE_* frozen to 0,1,2,3", ESPM_TWAI_STATE_STOPPED == 0 && ESPM_TWAI_STATE_RUNNING == 1 &&
          ESPM_TWAI_STATE_BUS_OFF == 2 && ESPM_TWAI_STATE_RECOVERING == 3);
    CHECK("sizeof(espm_rmt_symbol_t) == 8", sizeof(espm_rmt_symbol_t) == 8);
    CHECK("per-target tables match the independent ones",
          ESPM_TWAI_CONTROLLERS == X_TWAI_N && ESPM_RMT_TX_SLOTS == X_RMT_TX_N &&
          ESPM_RMT_RX_SLOTS == X_RMT_RX_N && ESPM_ONEWIRE_LINES == X_OW_N);
}

/* ─ TWAI-RMT-OW-PINS ─ */
static void t3_pins(void)
{
    printf("[l3-pins] pin guard for the four families (target %s)\n", TARGET_NAME);
    int bad = 0, n = 0;
    for (int p = 0; p < GPIO_NUM_MAX; p++) {
        int other = (p == P1) ? P2 : P1;
        int expect = x_input_only(p) ? -EINVAL : x_forb(p) ? -EPERM : 0;
        int r[3];
        l3_reset(); g_current = A; r[0] = wrap_twai_init(0, p, other, 500000);
        int claimed0 = s_bus.owner[ESPM_BUS_TWAI][0];
        l3_reset(); g_current = A; r[1] = wrap_rmt_tx_init(0, p, 1000000);
        l3_reset(); g_current = A; r[2] = wrap_onewire_init(0, p);
        for (int k = 0; k < 3; k++) if (r[k] != expect) { bad++; printf("    pin %d family %d rc %d expected %d\n", p, k, r[k], expect); }
        if (expect != 0 && claimed0) { bad++; printf("    pin %d left a TWAI claim\n", p); }
        n++;
    }
    CHECK("every pin: output families give the independent expectation (forbidden EPERM, input-only EINVAL, else 0)", bad == 0 && n == GPIO_NUM_MAX);
    bad = 0;
    for (int p = 0; p < GPIO_NUM_MAX; p++) {
        int other = (p == P1) ? P2 : P1;
        int expect = x_forb(p) ? -EPERM : 0;            /* an input may sit on an input-only pin */
        l3_reset(); g_current = A;
        int r1 = wrap_twai_init(0, other, p, 500000);
        l3_reset(); g_current = A;
        int r2 = wrap_rmt_rx_init(0, p, 1000000, 1000, 20000000);
        if (r1 != expect || r2 != expect) { bad++; printf("    rx pin %d: twai %d rmt_rx %d expected %d\n", p, r1, r2, expect); }
    }
    CHECK("every pin as an INPUT (twai rx, rmt_rx): forbidden EPERM, input-only pins accepted", bad == 0);
    l3_reset(); g_current = A;
    CHECK("twai pin -1 (tx) EINVAL", wrap_twai_init(0, -1, P2, 500000) == -EINVAL);
    CHECK("twai pin -1 (rx) EINVAL", wrap_twai_init(0, P1, -1, 500000) == -EINVAL);
    CHECK("twai tx == rx EINVAL, no claim", wrap_twai_init(0, P1, P1, 500000) == -EINVAL && s_bus.owner[ESPM_BUS_TWAI][0] == 0);
    CHECK("rmt_tx pin -1 EINVAL", wrap_rmt_tx_init(0, -1, 1000000) == -EINVAL);
    CHECK("rmt_rx pin -1 EINVAL", wrap_rmt_rx_init(0, -1, 1000000, 1000, 20000000) == -EINVAL);
    CHECK("onewire pin -1 EINVAL", wrap_onewire_init(0, -1) == -EINVAL);
    CHECK("pin out of range: EPERM (forbidden, not impossible)", wrap_twai_init(0, GPIO_NUM_MAX, P2, 500000) == -EPERM);
    CHECK("a refused pin never installs a driver", g_tw_n_install == 0 && g_rmt_n_new == 0);
#if CONFIG_IDF_TARGET_ESP32
    l3_reset(); g_current = A;
    CHECK("esp32: twai_init(0, 6, 7, 500000) -> -EPERM (flash pins)", wrap_twai_init(0, 6, 7, 500000) == -EPERM);
    CHECK("esp32: twai tx=34 (input only) -> -EINVAL", wrap_twai_init(0, 34, P2, 500000) == -EINVAL);
    CHECK("esp32: onewire on 39 (input only) -> -EINVAL", wrap_onewire_init(0, 39) == -EINVAL);
    CHECK("esp32: twai rx=34 is fine", wrap_twai_init(0, P1, 34, 500000) == 0);
#endif
}

/* ─ TWAI errno, one test per code ─ */
static void t3_errno_twai(void)
{
    printf("[l3-errno] TWAI\n");
    uint8_t d[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint32_t id = 0; size_t len = 0; bool ext = false, rtr = false; uint8_t out[8];
    l3_reset(); g_current = A;
    CHECK("init: controller out of range -> -EINVAL", wrap_twai_init(X_TWAI_N, P1, P2, 500000) == -EINVAL && wrap_twai_init(-1, P1, P2, 500000) == -EINVAL);
    CHECK("init: bitrate not in the table -> -EINVAL", wrap_twai_init(0, P1, P2, 123456) == -EINVAL && s_bus.owner[ESPM_BUS_TWAI][0] == 0);
    static const uint32_t br[14] = { 1000, 5000, 10000, 12500, 16000, 20000, 25000, 50000, 100000, 125000, 250000, 500000, 800000, 1000000 };
    int bad = 0, notsup = 0;
    for (int i = 0; i < 14; i++) {
        l3_reset(); g_current = A;
        int rc = wrap_twai_init(0, P1, P2, br[i]);
        bool slow_missing = false;
#if CONFIG_IDF_TARGET_ESP32
        slow_missing = br[i] <= 20000;
        if (br[i] >= 12500 && br[i] <= 20000) { if (rc != 0 && rc != -ENOTSUP) bad++; if (rc == -ENOTSUP) notsup++; continue; }  /* rev dependent in the IDF */
#endif
        if (slow_missing) { if (rc != -ENOTSUP || s_bus.owner[ESPM_BUS_TWAI][0] != 0 || g_tw_n_install != 0) bad++; else notsup++; }
        else if (rc != 0 || g_tw_last_timing.quanta_resolution_hz != br[i]) { bad++; printf("    bitrate %u rc %d timing %u\n", br[i], rc, g_tw_last_timing.quanta_resolution_hz); }
    }
    CHECK("all 14 ABI bitrates: a preset (timing matches) or -ENOTSUP with no claim, never -EINVAL", bad == 0);
#if CONFIG_IDF_TARGET_ESP32
    CHECK("esp32: 1K/5K/10K have no preset -> -ENOTSUP", notsup >= 3);
    l3_reset(); g_current = A;
    CHECK("esp32: twai_init(...,10000) -> -ENOTSUP, nothing installed, nothing claimed",
          wrap_twai_init(0, P1, P2, 10000) == -ENOTSUP && g_tw_n_install == 0 && s_bus.owner[ESPM_BUS_TWAI][0] == 0);
#else
    CHECK("non-esp32: every bitrate has a preset", notsup == 0);
#endif
    l3_reset(); g_current = A;
    CHECK("init ok: 0, NORMAL mode, tx queue, started, ESPM_RES_TWAI set",
          wrap_twai_init(0, P1, P2, 500000) == 0 && g_tw_n_install == 1 && g_tw_n_start == 1 &&
          g_tw_last_gen.mode == TWAI_MODE_NORMAL && g_tw_last_gen.tx_io == P1 && g_tw_last_gen.rx_io == P2 &&
          g_tw_last_gen.controller_id == 0 && (s_entries[0].resources & ESPM_RES_TWAI));
    g_current = B;
    CHECK("init: held by another module -> -EBUSY", wrap_twai_init(0, P1, P2, 500000) == -EBUSY);
    g_current = A;
    l3_reset(); g_current = A; g_tw_install_rc = ESP_ERR_INVALID_STATE;
    CHECK("init: controller already used by the firmware (INVALID_STATE) -> -EBUSY, claim given back",
          wrap_twai_init(0, P1, P2, 500000) == -EBUSY && s_bus.owner[ESPM_BUS_TWAI][0] == 0);
    g_tw_install_rc = ESP_ERR_NO_MEM;
    CHECK("init: NO_MEM -> -ENOMEM", wrap_twai_init(0, P1, P2, 500000) == -ENOMEM);
    g_tw_install_rc = ESP_FAIL;
    CHECK("init: other driver failure -> -EIO (never -1)", wrap_twai_init(0, P1, P2, 500000) == -EIO);
    g_tw_install_rc = ESP_OK; g_tw_start_rc = ESP_FAIL;
    CHECK("init: start fails -> -EIO, driver removed again, claim given back",
          wrap_twai_init(0, P1, P2, 500000) == -EIO && g_tw_n_uninst == 1 && !g_tw_inst[0] && s_bus.owner[ESPM_BUS_TWAI][0] == 0);

    /* send */
    l3_reset(); g_current = A;
    CHECK("send: not held -> -EPERM", wrap_twai_send(0, 1, d, 1, false, false, 0) == -EPERM);
    wrap_twai_init(0, P1, P2, 500000);
    CHECK("send: ok -> 0 and the frame reaches the driver intact",
          wrap_twai_send(0, 0x123, d, 8, false, false, 10) == 0 && g_tw_n_tx == 1 &&
          g_tw_last_tx.identifier == 0x123 && g_tw_last_tx.data_length_code == 8 && !g_tw_last_tx.extd &&
          memcmp(g_tw_last_tx.data, d, 8) == 0);
    CHECK("send: extended id 0x1FFFFFFF ok, flag set", wrap_twai_send(0, 0x1FFFFFFF, d, 1, true, false, 0) == 0 && g_tw_last_tx.extd);
    CHECK("send: standard id 0x7FF ok", wrap_twai_send(0, 0x7FF, d, 1, false, false, 0) == 0);
    int n0 = g_tw_n_tx;
    CHECK("send: standard id 0x800 -> -EINVAL (no truncation)", wrap_twai_send(0, 0x800, d, 1, false, false, 0) == -EINVAL);
    CHECK("send: extended id 0x20000000 -> -EINVAL", wrap_twai_send(0, 0x20000000, d, 1, true, false, 0) == -EINVAL);
    CHECK("send: len 9 -> -EINVAL", wrap_twai_send(0, 1, d, 9, false, false, 0) == -EINVAL);
    CHECK("send: data NULL with len > 0 -> -EINVAL", wrap_twai_send(0, 1, NULL, 4, false, false, 0) == -EINVAL);
    CHECK("send: rtr with NULL data is fine", wrap_twai_send(0, 1, NULL, 4, false, true, 0) == 0 && g_tw_last_tx.rtr && g_tw_last_tx.data_length_code == 4);
    CHECK("send: timeout 5001 -> -EINVAL, 5000 accepted", wrap_twai_send(0, 1, d, 1, false, false, 5001) == -EINVAL &&
          wrap_twai_send(0, 1, d, 1, false, false, 5000) == 0);
    CHECK("send: refused frames never reached the driver", g_tw_n_tx == n0 + 2);
    g_tw_txq_full = 1;
    CHECK("send: TX queue full for the whole delay -> -ETIMEDOUT", wrap_twai_send(0, 1, d, 1, false, false, 5) == -ETIMEDOUT);
    g_tw_txq_full = 0; g_tw_tx_rc = ESP_FAIL;
    CHECK("send: other driver failure -> -EIO", wrap_twai_send(0, 1, d, 1, false, false, 0) == -EIO);
    g_tw_tx_rc = ESP_OK; g_tw[0].st = TWAI_STATE_BUS_OFF;
    CHECK("send: BUS_OFF -> -ENETDOWN", wrap_twai_send(0, 1, d, 1, false, false, 0) == -ENETDOWN);
    g_tw[0].st = TWAI_STATE_RECOVERING;
    CHECK("send: RECOVERING -> -ENETDOWN", wrap_twai_send(0, 1, d, 1, false, false, 0) == -ENETDOWN);
    g_tw[0].st = TWAI_STATE_STOPPED;
    CHECK("send: STOPPED -> -ENETDOWN", wrap_twai_send(0, 1, d, 1, false, false, 0) == -ENETDOWN);

    /* recv */
    l3_reset(); g_current = A;
    CHECK("recv: not held -> -EPERM", wrap_twai_recv(0, &id, out, &len, &ext, &rtr, 0) == -EPERM);
    wrap_twai_init(0, P1, P2, 500000);
    CHECK("recv: NULL pointer -> -EINVAL", wrap_twai_recv(0, NULL, out, &len, &ext, &rtr, 0) == -EINVAL &&
          wrap_twai_recv(0, &id, out, &len, &ext, NULL, 0) == -EINVAL);
    CHECK("recv: timeout 5001 -> -EINVAL", wrap_twai_recv(0, &id, out, &len, &ext, &rtr, 5001) == -EINVAL);
    CHECK("recv: RUNNING and nothing received -> -ETIMEDOUT", wrap_twai_recv(0, &id, out, &len, &ext, &rtr, 5) == -ETIMEDOUT);
    g_tw_rx_msg.identifier = 0x1ABCDE01; g_tw_rx_msg.extd = 1; g_tw_rx_msg.data_length_code = 3; g_tw_rx_msg.data[0] = 9; g_tw_rx_msg.data[2] = 7;
    g_tw_rx_avail = 1; memset(out, 0xEE, 8);
    CHECK("recv: a frame -> 0 with every output filled, unused data bytes zeroed",
          wrap_twai_recv(0, &id, out, &len, &ext, &rtr, 5) == 0 && id == 0x1ABCDE01 && len == 3 && ext && !rtr &&
          out[0] == 9 && out[2] == 7 && out[3] == 0 && out[7] == 0);
    g_tw[0].st = TWAI_STATE_BUS_OFF;
    CHECK("recv: BUS_OFF and nothing received -> -ENETDOWN, NOT -ETIMEDOUT", wrap_twai_recv(0, &id, out, &len, &ext, &rtr, 5) == -ENETDOWN);
    g_tw[0].st = TWAI_STATE_RECOVERING; g_tw_polls_left = 99;
    CHECK("recv: RECOVERING -> -ENETDOWN", wrap_twai_recv(0, &id, out, &len, &ext, &rtr, 5) == -ENETDOWN);
    g_tw[0].st = TWAI_STATE_STOPPED;
    CHECK("recv: STOPPED -> -ENETDOWN", wrap_twai_recv(0, &id, out, &len, &ext, &rtr, 5) == -ENETDOWN);

    /* get_status / recover */
    l3_reset(); g_current = A;
    int st = -1; uint32_t te = 0, re = 0;
    CHECK("get_status: not held -> -EPERM", wrap_twai_get_status(0, &st, &te, &re) == -EPERM);
    CHECK("recover: not held -> -EPERM", wrap_twai_recover(0) == -EPERM);
    wrap_twai_init(0, P1, P2, 500000);
    g_tw_tx_err = 96; g_tw_rx_err = 5;
    CHECK("get_status: RUNNING=1 with both error counters", wrap_twai_get_status(0, &st, &te, &re) == 0 && st == 1 && te == 96 && re == 5);
    CHECK("get_status: NULL pointer -> -EINVAL", wrap_twai_get_status(0, NULL, &te, &re) == -EINVAL);
    g_tw[0].st = TWAI_STATE_BUS_OFF;
    CHECK("get_status: BUS_OFF=2", wrap_twai_get_status(0, &st, &te, &re) == 0 && st == 2);
    g_tw[0].st = TWAI_STATE_RECOVERING; g_tw_polls_left = 99;
    CHECK("get_status: RECOVERING=3", wrap_twai_get_status(0, &st, &te, &re) == 0 && st == 3);
    g_tw[0].st = TWAI_STATE_STOPPED;
    CHECK("get_status: STOPPED=0", wrap_twai_get_status(0, &st, &te, &re) == 0 && st == 0);
    /* the recover state machine: BUS_OFF -> RECOVERING -> STOPPED -> RUNNING */
    g_tw[0].st = TWAI_STATE_BUS_OFF; int s1 = g_tw_n_start;
    CHECK("recover 1: BUS_OFF -> initiate_recovery, rc 0", wrap_twai_recover(0) == 0 && g_tw_n_recov == 1 && g_tw[0].st == TWAI_STATE_RECOVERING);
    CHECK("recover while RECOVERING: no-op", wrap_twai_recover(0) == 0 && g_tw_n_recov == 1 && g_tw_n_start == s1);
    int guard = 0;
    while (guard++ < 10) { wrap_twai_get_status(0, &st, &te, &re); if (st == ESPM_TWAI_STATE_STOPPED) break; }
    CHECK("the IDF ends the recovery in STOPPED, not RUNNING", st == ESPM_TWAI_STATE_STOPPED);
    CHECK("recover 2: STOPPED -> twai_start, rc 0, RUNNING again", wrap_twai_recover(0) == 0 && g_tw_n_start == s1 + 1 && g_tw[0].st == TWAI_STATE_RUNNING);
    CHECK("recover while RUNNING: no-op", wrap_twai_recover(0) == 0 && g_tw_n_start == s1 + 1 && g_tw_n_recov == 1);
    /* the silence guard end to end, the 6.2 scenario on the fake: 40 sends then BUS_OFF */
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000); g_tw_busoff_after = 40;
    int q = 0; for (int i = 0; i < 40; i++) q += wrap_twai_send(0, 1, d, 1, false, false, 0) == 0;
    wrap_twai_get_status(0, &st, &te, &re);
    CHECK("40 sends queue with rc 0, then the node is BUS_OFF (state 2, tx_err risen)", q == 40 && st == 2 && te >= 8 * 40);
    CHECK("then send AND a timed-out recv both say -ENETDOWN",
          wrap_twai_send(0, 1, d, 1, false, false, 0) == -ENETDOWN && wrap_twai_recv(0, &id, out, &len, &ext, &rtr, 5) == -ENETDOWN);
}

/* ─ RMT errno ─ */
static espm_rmt_symbol_t ok_train[8];
static void t3_errno_rmt(void)
{
    printf("[l3-errno] RMT\n");
    for (int i = 0; i < 8; i++) { ok_train[i].duration0 = 10 + 10 * (i % 3); ok_train[i].level0 = i & 1; ok_train[i].duration1 = 20; ok_train[i].level1 = !(i & 1); }
    l3_reset(); g_current = A;
    CHECK("tx_init: channel out of range -> -EINVAL", wrap_rmt_tx_init(X_RMT_TX_N, P1, 1000000) == -EINVAL && wrap_rmt_tx_init(-1, P1, 1000000) == -EINVAL);
    CHECK("tx_init: resolution below 80 MHz/256 or above 80 MHz -> -EINVAL, the floor and 80000000 ok",
          wrap_rmt_tx_init(0, P1, 1000) == -EINVAL && wrap_rmt_tx_init(0, P1, 312499) == -EINVAL &&
          wrap_rmt_tx_init(0, P1, 80000001u) == -EINVAL &&
          s_bus.owner[ESPM_BUS_RMT_TX][0] == 0 && wrap_rmt_tx_init(0, P1, 312500) == 0);
    l3_reset(); g_current = A;
    CHECK("tx_init ok: channel created with queue depth 1, no open drain, enabled, ESPM_RES_RMT set",
          wrap_rmt_tx_init(0, P1, 1000000) == 0 && g_rmt_n_new == 1 && g_last_tx_depth == 1 && !g_last_tx_od &&
          g_rmt_n_en == 1 && (s_entries[0].resources & ESPM_RES_RMT) && s_rmt_tx[0].buf);
    g_current = B;
    CHECK("tx_init: slot held by another module -> -EBUSY", wrap_rmt_tx_init(0, P1, 1000000) == -EBUSY);
    CHECK("tx slots and rx slots are two different spaces: B takes rx 0 while A holds tx 0",
          wrap_rmt_rx_init(0, P2, 1000000, 1000, 20000000) == 0);
    l3_reset(); g_current = A; g_rmt_pool = 0;
    CHECK("tx_init: hardware pool empty -> -ENOSPC, claim given back, buffer freed",
          wrap_rmt_tx_init(0, P1, 1000000) == -ENOSPC && s_bus.owner[ESPM_BUS_RMT_TX][0] == 0 && s_rmt_tx[0].buf == NULL);
    g_rmt_pool = 8; g_rmt_new_rc = ESP_ERR_NO_MEM;
    CHECK("tx_init: NO_MEM -> -ENOMEM", wrap_rmt_tx_init(0, P1, 1000000) == -ENOMEM);
    g_rmt_new_rc = ESP_ERR_INVALID_ARG;
    CHECK("tx_init: IDF refuses the resolution -> -EINVAL", wrap_rmt_tx_init(0, P1, 1000000) == -EINVAL);
    g_rmt_new_rc = ESP_FAIL;
    CHECK("tx_init: other failure -> -EIO", wrap_rmt_tx_init(0, P1, 1000000) == -EIO);
    g_rmt_new_rc = ESP_OK;

    /* tx_symbols */
    l3_reset(); g_current = A;
    CHECK("tx_symbols: not held -> -EPERM", wrap_rmt_tx_symbols(0, ok_train, 8, 10) == -EPERM);
    wrap_rmt_tx_init(0, P1, 1000000);
    CHECK("tx_symbols: 8 symbols -> 0 after the train went out IN FULL (wait_all_done called)",
          wrap_rmt_tx_symbols(0, ok_train, 8, 10) == 0 && g_tx_ntrain == 8 && g_tx_busy == NULL && g_rmt_n_wait >= 2);
    int bad = 0;
    for (int i = 0; i < 8; i++)
        if (g_tx_train[i] != X_WORD(ok_train[i].duration0, ok_train[i].level0, ok_train[i].duration1, ok_train[i].level1)) bad++;
    CHECK("tx_symbols: each symbol packed into the 32-bit hardware word (d0 | l0<<15 | d1<<16 | l1<<31)", bad == 0);
    CHECK("tx_symbols: timeout 5001 -> -EINVAL", wrap_rmt_tx_symbols(0, ok_train, 8, 5001) == -EINVAL);
    g_tx_stall = 1;
    CHECK("tx_symbols: train not finished within timeout_ms -> -ETIMEDOUT (train keeps going)",
          wrap_rmt_tx_symbols(0, ok_train, 8, 5) == -ETIMEDOUT && g_tx_busy != NULL);
    CHECK("the driver still holds the CHANNEL buffer, not the module's array",
          g_tx_buf == (const void *)s_rmt_tx[0].buf && g_tx_buf != (const void *)ok_train);
    CHECK("tx_symbols: previous train still out after the drain bound -> -EAGAIN, nothing new sent",
          wrap_rmt_tx_symbols(0, ok_train, 8, 5) == -EAGAIN && g_rmt_n_tx == 2);
    g_tx_stall = 0;
    CHECK("tx_symbols: once it is over the next call waits, then sends", wrap_rmt_tx_symbols(0, ok_train, 8, 5) == 0);
    xSemaphoreTake(s_rmt_txl[0], 0);
    CHECK("tx_symbols: lock not obtained in its bound -> -EAGAIN", wrap_rmt_tx_symbols(0, ok_train, 8, 5) == -EAGAIN);
    xSemaphoreGive(s_rmt_txl[0]);
    g_rmt_new_rc = ESP_OK;

    /* rx_init / rx_symbols */
    l3_reset(); g_current = A;
    CHECK("rx_init: slot out of range -> -EINVAL", wrap_rmt_rx_init(X_RMT_RX_N, P1, 1000000, 1000, 20000000) == -EINVAL);
    CHECK("rx_init: min_ns >= max_ns -> -EINVAL", wrap_rmt_rx_init(0, P1, 1000000, 5000, 5000) == -EINVAL &&
          wrap_rmt_rx_init(0, P1, 1000000, 9000, 5000) == -EINVAL);
    CHECK("rx_init: max_ns == 0 -> -EINVAL", wrap_rmt_rx_init(0, P1, 1000000, 0, 0) == -EINVAL);
    CHECK("rx_init: max_ns beyond 15 bits of ticks (40000 ticks at 1 MHz) -> -EINVAL, 32767 ticks ok",
          wrap_rmt_rx_init(0, P1, 1000000, 1000, 40000000u) == -EINVAL && wrap_rmt_rx_init(0, P1, 1000000, 1000, 32767000u) == 0);
    l3_reset(); g_current = A; g_rmt_pool = 0;
    CHECK("rx_init: pool empty -> -ENOSPC", wrap_rmt_rx_init(0, P1, 1000000, 1000, 20000000) == -ENOSPC);
    g_rmt_pool = 8;
    CHECK("rx_init ok, thresholds handed to the driver at receive time", wrap_rmt_rx_init(0, P1, 1000000, 1000, 20000000) == 0 &&
          (s_entries[0].resources & ESPM_RES_RMT));
    espm_rmt_symbol_t out[16]; size_t cnt;
    g_rx_ntrain = 8; for (int i = 0; i < 8; i++) g_rx_train[i] = X_WORD(10 + i, i & 1, 100 + i, !(i & 1));
    cnt = 16;
    CHECK("rx_symbols: full train -> 0, *inout_count = 8, every field unpacked",
          wrap_rmt_rx_symbols(0, out, &cnt, 50) == 0 && cnt == 8 && g_rx_min_ns == 1000 && g_rx_max_ns == 20000000);
    bad = 0;
    for (int i = 0; i < 8; i++) if (out[i].duration0 != 10 + i || out[i].level0 != (i & 1) || out[i].duration1 != 100 + i || out[i].level1 != !(i & 1)) bad++;
    CHECK("rx_symbols: the 8 symbols are the ones received", bad == 0);
    cnt = 4; memset(out, 0, sizeof(out));
    CHECK("rx_symbols: copy capacity 4 < 8 received -> -EOVERFLOW, count = 4 copied (never 0)",
          wrap_rmt_rx_symbols(0, out, &cnt, 50) == -EOVERFLOW && cnt == 4 && out[3].duration0 == 13 && out[4].duration0 == 0);
    g_rx_last = 0; cnt = 16;
    CHECK("rx_symbols: IDF says is_last == 0 (data cut) -> -EOVERFLOW with the 8 copied",
          wrap_rmt_rx_symbols(0, out, &cnt, 50) == -EOVERFLOW && cnt == 8);
    g_rx_last = 1; g_rx_ntrain = 300; for (int i = 0; i < 300; i++) g_rx_train[i] = X_WORD(5, 0, 5, 1);
    cnt = 256;
    CHECK("rx_symbols: a train that fills the whole 256-symbol buffer may be cut -> -EOVERFLOW, never 0",
          wrap_rmt_rx_symbols(0, (espm_rmt_symbol_t *)calloc(256, 8), &cnt, 50) == -EOVERFLOW);
    g_rx_ntrain = 8; cnt = 0;
    CHECK("rx_symbols: *inout_count == 0 -> -EINVAL", wrap_rmt_rx_symbols(0, out, &cnt, 50) == -EINVAL);
    cnt = 16;
    CHECK("rx_symbols: NULL out / NULL count -> -EINVAL", wrap_rmt_rx_symbols(0, NULL, &cnt, 50) == -EINVAL && wrap_rmt_rx_symbols(0, out, NULL, 50) == -EINVAL);
    CHECK("rx_symbols: timeout 5001 -> -EINVAL", wrap_rmt_rx_symbols(0, out, &cnt, 5001) == -EINVAL);
    g_rx_mode = 1; int dis0 = g_rmt_n_dis, en0 = g_rmt_n_en; cnt = 16;
    CHECK("rx_symbols: nothing received within timeout_ms -> -ETIMEDOUT, the armed receive is cancelled (disable+enable)",
          wrap_rmt_rx_symbols(0, out, &cnt, 20) == -ETIMEDOUT && g_rmt_n_dis == dis0 + 1 && g_rmt_n_en == en0 + 1 && !g_rc[0].armed && g_uaf == 0);
    g_rx_mode = 0; cnt = 16;
    CHECK("rx_symbols: works again after the cancel", wrap_rmt_rx_symbols(0, out, &cnt, 50) == 0 && cnt == 8);
    g_current = B;
    CHECK("rx_symbols: not held -> -EPERM", wrap_rmt_rx_symbols(0, out, &cnt, 50) == -EPERM);
    g_current = A;
    xSemaphoreTake(s_rmt_rxl[0], 0);
    CHECK("rx_symbols: lock not obtained -> -EAGAIN", wrap_rmt_rx_symbols(0, out, &cnt, 50) == -EAGAIN);
    xSemaphoreGive(s_rmt_rxl[0]);
}

/* ─ TWAI-RMT-OW-RMT-INV ─ */
static void t3_rmt_inv(void)
{
    printf("[l3-rmt-inv] malformed trains are refused, never mangled\n");
    l3_reset(); g_current = A;
    wrap_rmt_tx_init(0, P1, 1000000);
    espm_rmt_symbol_t s[300]; for (int i = 0; i < 300; i++) { s[i].duration0 = 10; s[i].level0 = 1; s[i].duration1 = 10; s[i].level1 = 0; }
    int n0 = g_rmt_n_tx;
    s[0].duration0 = 0;
    CHECK("duration0 == 0 -> -EINVAL", wrap_rmt_tx_symbols(0, s, 4, 10) == -EINVAL);
    s[0].duration0 = 10; s[1].duration1 = 0;
    CHECK("duration1 == 0 in the MIDDLE of the train -> -EINVAL", wrap_rmt_tx_symbols(0, s, 4, 10) == -EINVAL);
    s[1].duration1 = 10; s[3].duration1 = 0;
    CHECK("duration1 == 0 in the LAST symbol -> accepted (end of train)", wrap_rmt_tx_symbols(0, s, 4, 10) == 0 && g_tx_ntrain == 4 && (g_tx_train[3] >> 16 & 0x7FFF) == 0);
    s[3].duration1 = 10; s[2].duration0 = 32768;
    CHECK("duration0 == 32768 -> -EINVAL (never truncated to 15 bits)", wrap_rmt_tx_symbols(0, s, 4, 10) == -EINVAL);
    s[2].duration0 = 32767;
    CHECK("duration0 == 32767 accepted", wrap_rmt_tx_symbols(0, s, 4, 10) == 0);
    s[2].duration0 = 10; s[2].duration1 = 32768;
    CHECK("duration1 == 32768 -> -EINVAL", wrap_rmt_tx_symbols(0, s, 4, 10) == -EINVAL);
    s[2].duration1 = 10; s[1].level0 = 2;
    CHECK("level0 == 2 -> -EINVAL", wrap_rmt_tx_symbols(0, s, 4, 10) == -EINVAL);
    s[1].level0 = 1; s[1].level1 = 7;
    CHECK("level1 == 7 -> -EINVAL", wrap_rmt_tx_symbols(0, s, 4, 10) == -EINVAL);
    s[1].level1 = 0;
    CHECK("count == 0 -> -EINVAL", wrap_rmt_tx_symbols(0, s, 0, 10) == -EINVAL);
    CHECK("count == 257 -> -EINVAL, 256 accepted", wrap_rmt_tx_symbols(0, s, 257, 10) == -EINVAL && wrap_rmt_tx_symbols(0, s, 256, 10) == 0);
    CHECK("symbols == NULL -> -EINVAL", wrap_rmt_tx_symbols(0, NULL, 4, 10) == -EINVAL);
    int sent_before_long = g_rmt_n_tx;
    for (int i = 0; i < 40; i++) { s[i].duration0 = 32767; s[i].duration1 = 32767; }
    CHECK("a train lasting more than 1 s at the channel resolution (40 x 65534 ticks at 1 MHz) -> -EINVAL, nothing sent",
          wrap_rmt_tx_symbols(0, s, 40, 10) == -EINVAL && g_rmt_n_tx == sent_before_long);
    CHECK("15 x 65534 ticks = 0.98 s accepted", wrap_rmt_tx_symbols(0, s, 15, 10) == 0);
    CHECK("only the 4 accepted trains reached the driver: every refusal stopped before rmt_transmit", g_rmt_n_tx == n0 + 4);
}

/* ─ 1-Wire errno ─ */
static void t3_errno_ow(void)
{
    printf("[l3-errno] 1-Wire\n");
    uint8_t roms[16 * 8];
    l3_reset(); g_current = A;
    CHECK("init: line out of range -> -EINVAL", wrap_onewire_init(X_OW_N, P1) == -EINVAL && wrap_onewire_init(-1, P1) == -EINVAL);
    CHECK("init ok: RX then TX channel (2 hardware channels), TX open-drain + loopback, ESPM_RES_RMT, no logical RMT slot taken",
          wrap_onewire_init(0, P1) == 0 && g_rmt_n_new == 2 && g_last_tx_od == 1 && g_last_tx_lb == 1 &&
          (s_entries[0].resources & ESPM_RES_RMT) && s_bus.owner[ESPM_BUS_RMT_TX][0] == 0 && s_bus.owner[ESPM_BUS_RMT_RX][0] == 0 &&
          g_rc[0].kind == 1 && g_rc[1].kind == 0);
    g_current = B;
    CHECK("init: line held by another module -> -EBUSY", wrap_onewire_init(0, P1) == -EBUSY);
    l3_reset(); g_current = A; g_rmt_pool = 1;
    CHECK("init: only one hardware channel left (needs two) -> -ENOSPC, the first one given back, claim released",
          wrap_onewire_init(0, P1) == -ENOSPC && g_rmt_pool == 1 && s_bus.owner[ESPM_BUS_ONEWIRE][0] == 0);
    g_rmt_pool = 8; g_rmt_new_rc = ESP_ERR_NO_MEM;
    CHECK("init: NO_MEM -> -ENOMEM", wrap_onewire_init(0, P1) == -ENOMEM);
    g_rmt_new_rc = ESP_FAIL;
    CHECK("init: other failure -> -EIO", wrap_onewire_init(0, P1) == -EIO);
    g_rmt_new_rc = ESP_OK;

    /* no slave */
    l3_reset(); g_current = A; g_rx_mode = 2;
    wrap_onewire_init(0, P1);
    CHECK("write before any reset -> -ENODEV", wrap_onewire_write_byte(0, 0x55) == -ENODEV);
    CHECK("reset on a silent line -> 0 (no presence)", wrap_onewire_reset(0) == 0);
    int tx0 = g_rmt_n_tx;
    CHECK("write without presence -> -ENODEV (and nothing sent)", wrap_onewire_write_byte(0, 0x55) == -ENODEV && g_rmt_n_tx == tx0);
    CHECK("read without presence -> -ENODEV, never a phantom 0xFF", wrap_onewire_read_byte(0) == -ENODEV && g_rmt_n_tx == tx0);
    CHECK("search without presence -> -ENODEV", wrap_onewire_search_rom(0, roms, 4) == -ENODEV);
    /* line low before the pulse */
    g_gpio_level = 0; tx0 = g_rmt_n_tx;
    CHECK("reset with the line LOW before the pulse -> -EIO, no pulse sent", wrap_onewire_reset(0) == -EIO && g_rmt_n_tx == tx0);
    g_gpio_level = 1; g_ow_present = 1; g_ow_level_after = 0;
    CHECK("reset: the line does not come back up after the window -> -EIO, presence not recorded",
          wrap_onewire_reset(0) == -EIO && wrap_onewire_write_byte(0, 1) == -ENODEV);
    g_gpio_level = 1; g_ow_level_after = -1;
    /* presence */
    CHECK("reset with a slave -> 1", wrap_onewire_reset(0) == 1);
    g_ow_rd[0] = 0xA5; g_ow_rd[1] = 0x3C; g_ow_rd[2] = 0x00; g_ow_rd_n = 3;
    CHECK("write_byte 0xBE (command) -> 0, slots LSB first",
          wrap_onewire_write_byte(0, 0xBE) == 0 && g_tx_ntrain == 8 &&
          (g_tx_train[0] & 0x7FFF) == 60 && (g_tx_train[1] & 0x7FFF) == 6);   /* 0xBE = 10111110: bit0 = 0 (60 us), bit1 = 1 (6 us) */
    CHECK("read_byte -> 0xA5 (the slave's first byte)", wrap_onewire_read_byte(0) == 0xA5);
    CHECK("read_byte -> 0x3C", wrap_onewire_read_byte(0) == 0x3C);
    CHECK("read_byte -> 0x00 is a value, not an error", wrap_onewire_read_byte(0) == 0);
    g_ow_rx_silent = 1; int dis0 = g_rmt_n_dis;
    CHECK("read_byte with a dead capture -> -EIO and the armed receive is cancelled", wrap_onewire_read_byte(0) == -EIO && g_rmt_n_dis == dis0 + 1);
    g_ow_rx_silent = 0; g_tx_stall = 1;
    CHECK("write_byte with the TX train never ending -> -EIO", wrap_onewire_write_byte(0, 0x11) == -EIO);
    g_tx_stall = 0;
    xSemaphoreTake(s_ow_lock[0], 0);
    CHECK("reset: line lock not obtained -> -EAGAIN", wrap_onewire_reset(0) == -EAGAIN);
    xSemaphoreGive(s_ow_lock[0]);
    g_current = B;
    CHECK("another module -> -EPERM on every 1-Wire transfer", fam_io_all(F_OW, -EPERM));
}

/* ─ TWAI-RMT-OW-OW-CRC ─ */
static void t3_ow_crc(void)
{
    printf("[l3-ow-crc] search_rom: CRC8 mandatory, bounded\n");
    crc_tab_init();
    static const uint8_t known[8] = { 0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00, 0xA2 };   /* a published DS18S20 ROM */
    CHECK("the independent CRC table validates a published ROM (crc over 8 bytes == 0)", tcrc(known, 8) == 0);
    CHECK("the firmware CRC agrees on it", ow_crc8(known, 8) == 0 && ow_crc8(known, 7) == 0xA2);
    uint8_t out[16 * 8];
    l3_reset(); g_current = A; ow_up(); wrap_onewire_init(0, P1);
    mk_rom(0, 0x28, 0xFF, 0x4C); g_ow_nrom = 1;
    memset(out, 0, sizeof(out));
    CHECK("one valid ROM -> 1, rendered byte for byte", wrap_onewire_search_rom(0, out, 4) == 1 && memcmp(out, g_ow_rom[0], 8) == 0);
    mk_rom(1, 0x10, 0x12, 0x34); mk_rom(2, 0x28, 0xAA, 0x55); g_ow_nrom = 3;
    memset(out, 0, sizeof(out));
    int n = wrap_onewire_search_rom(0, out, 8);
    int found = 0;
    for (int i = 0; i < n; i++) for (int r = 0; r < 3; r++) if (memcmp(out + 8 * i, g_ow_rom[r], 8) == 0) found |= 1 << r;
    CHECK("three valid ROMs -> 3, each one found exactly once", n == 3 && found == 7);
    memset(out, 0, sizeof(out));
    int rc = wrap_onewire_search_rom(0, out, 2);
    int v = 0; for (int i = 0; i < 2; i++) v += tcrc(out + 8 * i, 8) == 0 && out[8 * i] != 0;
    CHECK("max_roms 2 with 3 devices -> -ENOSPC and out_roms holds 2 VALID ROMs", rc == -ENOSPC && v == 2);
    CHECK("max_roms == the number of devices -> that number, not -ENOSPC", wrap_onewire_search_rom(0, out, 3) == 3);
    /* corrupt CRC: one bit of the CRC byte flipped */
    g_ow_nrom = 1; g_ow_rom[0][7] ^= 0x01;
    memset(out, 0x5A, sizeof(out));
    CHECK("a ROM with a wrong CRC (one bit flipped) -> -EIO", wrap_onewire_search_rom(0, out, 4) == -EIO);
    g_ow_rom[0][7] ^= 0x01;
    g_ow_rom[0][3] ^= 0x80;     /* a flipped ID bit instead of a flipped CRC bit */
    CHECK("a ROM with a flipped ID bit -> -EIO", wrap_onewire_search_rom(0, out, 4) == -EIO);
    g_ow_rom[0][3] ^= 0x80;
    CHECK("the valid ROM is rendered again once restored", wrap_onewire_search_rom(0, out, 4) == 1);
    g_ow_nrom = 2; g_ow_rom[1][7] ^= 0x04;
    CHECK("two devices, the second with a bad CRC -> -EIO, the whole search is refused", wrap_onewire_search_rom(0, out, 4) == -EIO);
    g_ow_rom[1][7] ^= 0x04;
    CHECK("max_roms 17 -> -EINVAL", wrap_onewire_search_rom(0, out, 17) == -EINVAL);
    CHECK("max_roms 16 accepted", wrap_onewire_search_rom(0, out, 16) == 2);
    CHECK("max_roms 0 -> -EINVAL", wrap_onewire_search_rom(0, out, 0) == -EINVAL);
    CHECK("out_roms NULL -> -EINVAL", wrap_onewire_search_rom(0, NULL, 4) == -EINVAL);
    /* nobody answers (every device dropped out): both bits read 1 */
    g_ow_nrom = 0; g_ow_present = 1;
    CHECK("presence but no device answers the search (id=cmp=1) -> -EIO", wrap_onewire_search_rom(0, out, 4) == -EIO);
    /* 1 s global bound */
    g_ow_nrom = 3; g_now_step = 100000;   /* 100 ms of virtual time per clock read */
    CHECK("the search is bounded at 1000 ms overall -> -ETIMEDOUT", wrap_onewire_search_rom(0, out, 8) == -ETIMEDOUT);
    g_now_step = 0;
}

/* ─ TWAI-RMT-OW-POSS ─ */
static void t3_poss(void)
{
    printf("[l3-poss] possession of the four bus types\n");
    for (int f = 0; f < F_N; f++) {
        char nm[96];
        l3_reset(); g_current = A;
        snprintf(nm, sizeof nm, "%s: A claims index 0", F_NAME[f]);
        CHECK(nm, fam_init(f) == 0 && s_bus.owner[F_TYPE[f]][0] == 1);
        g_current = B;
        snprintf(nm, sizeof nm, "%s: B on the same index -> -EBUSY", F_NAME[f]);
        CHECK(nm, fam_init(f) == -EBUSY);
        snprintf(nm, sizeof nm, "%s: B's I/O without a claim -> -EPERM (every syscall)", F_NAME[f]);
        CHECK(nm, fam_io_all(f, -EPERM));
        g_current = A;
        s_entries[0].in_use = 1;
        espm_registry_on_module_killed("modA", NULL);      /* panic, a borrower is alive */
        g_current = B;
        snprintf(nm, sizeof nm, "%s: A killed with a live borrower: bus still HELD, B -> -EBUSY (not DIRTY, not FREE)", F_NAME[f]);
        CHECK(nm, s_bus.owner[F_TYPE[f]][0] == 1 && fam_init(f) == -EBUSY);
        l3_reset(); g_current = A;
        fam_init(f);
        s_entries[0].dying = true;
        snprintf(nm, sizeof nm, "%s: I/O of a DYING module -> -EPERM", F_NAME[f]);
        CHECK(nm, fam_io_all(f, -EPERM));
        l3_reset(); g_current = A;
        snprintf(nm, sizeof nm, "%s: an index nobody initialised -> -EPERM (no implicit claim)", F_NAME[f]);
        CHECK(nm, fam_io_all(f, -EPERM) && s_bus.owner[F_TYPE[f]][0] == 0);
    }
    /* possession re-checked AFTER the lock: the bus is handed on while a sender waits */
    uint8_t d[2] = {1, 2};
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000);
    xSemaphoreTake(s_twai_txl[0], 0);                      /* a long transfer of the same module holds it */
    struct { int rc; } r = { 99 };
    pthread_t t;
    void *th(void *a) { (void)a; g_current = A; r.rc = wrap_twai_send(0, 1, d, 1, false, false, 0); return NULL; }
    pthread_create(&t, NULL, th, NULL);
    usleep(50000);
    espm_registry_bus_release(ESPM_BUS_TWAI, 0);           /* the module loses the controller meanwhile */
    xSemaphoreGive(s_twai_txl[0]);
    pthread_join(t, NULL);
    CHECK("twai_send waiting on the lock re-checks possession after it: -EPERM, nothing transmitted", r.rc == -EPERM && g_tw_n_tx == 0);
}

/* ─ driver removal only at the claim of a DIRTY bus, on the claimer's task ─ */
static void t3_h1(void)
{
    printf("[l3-h1] driver removal only at the claim of a DIRTY bus, on the claimer's task\n");
    TaskHandle_t disp = (TaskHandle_t)0x3000;
    for (int f = 0; f < F_N; f++) {
        char nm[112];
        int *uninst = f == F_TWAI ? &g_tw_n_uninst : &g_rmt_n_del;
        int per = f == F_OW ? 2 : 1;       /* 1-Wire owns two hardware channels */
        /* panic path / clean unload path: no driver call at all */
        l3_reset(); g_current = A; ow_up(); g_rx_mode = 2;
        fam_init(f); g_del_use_real = 1; g_del_in_panic_ctx = 1;
        espm_registry_on_module_killed("modA", NULL);
        snprintf(nm, sizeof nm, "%s: panic-kill -> DIRTY, zero driver call, zero violation", F_NAME[f]);
        CHECK(nm, s_bus.owner[F_TYPE[f]][0] == ESPM_BUS_DIRTY && g_del_calls == 0 && g_del_violation == 0 && *uninst == 0 && g_rmt_n_dis == 0 && g_tw_n_stop == 0);
        l3_reset(); g_current = A; g_rx_mode = 2;
        fam_init(f); g_del_use_real = 1; g_del_in_panic_ctx = 1;
        _release_buses_clean(&s_entries[0]); _finish_teardown(&s_entries[0]);
        snprintf(nm, sizeof nm, "%s: clean unload (dispatcher) -> DIRTY, zero driver call", F_NAME[f]);
        CHECK(nm, s_bus.owner[F_TYPE[f]][0] == ESPM_BUS_DIRTY && g_del_calls == 0 && g_del_violation == 0 && *uninst == 0 && g_rmt_n_dis == 0 && g_tw_n_stop == 0);
        /* claim from the borrowed dispatcher: -EAGAIN, still zero driver call */
        l3_reset(); g_current = A; g_rx_mode = 2;
        fam_init(f); _release_buses_clean(&s_entries[0]); g_del_use_real = 1;
        s_entries[0].borrower = disp; g_current = disp;
        snprintf(nm, sizeof nm, "%s: DIRTY claim from the dispatcher -> -EAGAIN, driver untouched", F_NAME[f]);
        CHECK(nm, fam_init(f) == -EAGAIN && g_del_calls == 0 && *uninst == 0 && s_bus.owner[F_TYPE[f]][0] == ESPM_BUS_DIRTY);
        g_current = A;
        snprintf(nm, sizeof nm, "%s: same claim from the module's task -> driver removed exactly once, then HELD and reinstalled", F_NAME[f]);
        int inst_before = f == F_TWAI ? g_tw_n_install : g_rmt_n_new;
        CHECK(nm, fam_init(f) == 0 && g_del_calls == 1 && *uninst == per && s_bus.owner[F_TYPE[f]][0] == 1 &&
                  (f == F_TWAI ? g_tw_n_install : g_rmt_n_new) == inst_before + (f == F_TWAI ? 1 : per));
    }
    /* B's claim of A's DIRTY bus, end to end: one real uninstall seen on B's task, none before */
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000);
    espm_registry_on_module_killed("modA", NULL);
    CHECK("twai e2e: after A's kill the controller is still installed and RUNNING (D-TWAI-1, accepted)", g_tw_inst[0] && g_tw[0].st == TWAI_STATE_RUNNING && g_tw_n_uninst == 0);
    g_current = B; g_del_use_real = 1;
    CHECK("twai e2e: B claims -> stop, uninstall, reinstall; B owns the controller",
          wrap_twai_init(0, P3, P4, 250000) == 0 && g_tw_n_stop == 1 && g_tw_n_uninst == 1 && g_tw_n_install == 2 &&
          g_tw_last_gen.tx_io == P3 && s_bus.owner[ESPM_BUS_TWAI][0] == 2);
    /* a controller left RECOVERING waits for the end of the recovery (bounded) */
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000);
    g_tw[0].st = TWAI_STATE_RECOVERING; g_tw_polls_left = 4;
    CHECK("twai teardown of a RECOVERING controller: waits for STOPPED then uninstalls (no stop call)",
          twai_bus_teardown(0) == 0 && g_tw_n_uninst == 1 && g_tw_n_stop == 0);
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000);
    g_tw[0].st = TWAI_STATE_RECOVERING; g_tw_polls_left = 100000;
    CHECK("twai teardown of a controller that never leaves RECOVERING: bounded -> -EIO, no uninstall", twai_bus_teardown(0) == -EIO && g_tw_n_uninst == 0);
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000); g_tw[0].st = TWAI_STATE_BUS_OFF;
    CHECK("twai teardown of a BUS_OFF controller: uninstalled as is", twai_bus_teardown(0) == 0 && g_tw_n_uninst == 1);
    l3_reset();
    CHECK("teardown of things never brought up: 0, driver untouched",
          twai_bus_teardown(0) == 0 && rmt_tx_bus_teardown(0) == 0 && rmt_rx_bus_teardown(0) == 0 && onewire_bus_teardown(0) == 0 &&
          g_tw_n_uninst == 0 && g_rmt_n_del == 0);
    /* RMT teardown order: channel first (disable, del), buffer freed AFTER, train in flight drained */
    static int order_seen, freed_after_del;
    void hook(void *p) { if (p && p == (void *)s_rmt_tx[0].buf) { order_seen++; freed_after_del = g_rmt_n_del == 1; } }
    l3_reset(); g_current = A; wrap_rmt_tx_init(0, P1, 1000000);
    espm_rmt_symbol_t sy = { 10, 1, 10, 0 };
    g_tx_stall = 1; wrap_rmt_tx_symbols(0, &sy, 1, 1);            /* train left in flight */
    order_seen = freed_after_del = 0; g_free_hook = hook;
    CHECK("rmt_tx teardown with a train in flight: rc 0", rmt_tx_bus_teardown(0) == 0);
    g_free_hook = NULL;
    CHECK("rmt_tx teardown: buffer freed exactly once, AFTER rmt_del_channel", order_seen == 1 && freed_after_del);
    CHECK("rmt_tx teardown: no buffer freed under a transmission in flight (no UAF), encoder deleted", g_uaf == 0 && g_rmt_n_encdel == 1 && s_rmt_tx[0].buf == NULL);
    l3_reset(); g_current = A; wrap_rmt_rx_init(0, P1, 1000000, 1000, 20000000); g_rx_mode = 1;
    espm_rmt_symbol_t o[2]; size_t cn = 2; (void)o; (void)cn;
    g_rc[0].armed = true; owned_add(s_rmt_rx[0].buf); g_rc[0].buf = s_rmt_rx[0].buf;
    CHECK("rmt_rx teardown with a receive armed: disabled before deleted, buffer released, no UAF",
          rmt_rx_bus_teardown(0) == 0 && g_uaf == 0 && g_rmt_n_dis == 1 && g_rmt_n_del == 1);
}

/* ─ TWAI-RMT-OW-QUAR ─ */
static void t3_quar(void)
{
    printf("[l3-quar] a failed driver removal quarantines the bus\n");
    for (int f = 0; f < F_N; f++) {
        char nm[112];
        l3_reset(); g_current = A; g_rx_mode = 2;
        fam_init(f); espm_registry_on_module_killed("modA", NULL);
        g_del_use_real = 1;
        if (f == F_TWAI) g_tw_uninst_rc = ESP_FAIL; else g_rmt_del_rc = ESP_FAIL;
        g_current = B;
        snprintf(nm, sizeof nm, "%s: removal fails -> B gets -EBUSY and the bus is QUARANTINED (0xFF)", F_NAME[f]);
        CHECK(nm, fam_init(f) == -EBUSY && s_bus.owner[F_TYPE[f]][0] == ESPM_BUS_QUARANTINED && g_del_calls == 1);
        g_tw_uninst_rc = ESP_OK; g_rmt_del_rc = ESP_OK;
        snprintf(nm, sizeof nm, "%s: still refused once the driver would cooperate (until reboot)", F_NAME[f]);
        CHECK(nm, fam_init(f) == -EBUSY && g_del_calls == 1);
        g_current = A; s_entries[0].state = ESPM_STATE_RUNNING; strcpy(s_entries[0].name, "modA"); s_entries[0].task = A; s_entries[0].dying = false;
        snprintf(nm, sizeof nm, "%s: even the original slot cannot claim it", F_NAME[f]);
        CHECK(nm, fam_init(f) == -EBUSY);
        /* the resource lock is taken with a bounded delay: a held lock -> rc != 0 -> quarantine, never a blind teardown */
        l3_reset(); g_current = A; g_rx_mode = 2;
        fam_init(f);
        if (f == F_TWAI) xSemaphoreTake(s_twai_txl[0], 0); else if (f == F_RMT_TX) xSemaphoreTake(s_rmt_txl[0], 0);
        else if (f == F_RMT_RX) xSemaphoreTake(s_rmt_rxl[0], 0); else xSemaphoreTake(s_ow_lock[0], 0);
        int rc = real_bus_driver_delete(F_TYPE[f], 0);
        snprintf(nm, sizeof nm, "%s: resource lock held (an in-flight transfer) -> teardown gives up (rc != 0), driver untouched", F_NAME[f]);
        CHECK(nm, rc != 0 && g_tw_n_uninst == 0 && g_rmt_n_del == 0);
        if (f == F_TWAI) xSemaphoreGive(s_twai_txl[0]); else if (f == F_RMT_TX) xSemaphoreGive(s_rmt_txl[0]);
        else if (f == F_RMT_RX) xSemaphoreGive(s_rmt_rxl[0]); else xSemaphoreGive(s_ow_lock[0]);
    }
}

/* ─ (a) the 1-Wire teardown attempts BOTH channels; (b) a failed re-enable after
 * an RX cancel leaves the state coherent and is retried at the next use. */
static void t3_medium(void)
{
    printf("[l3-medium] 1-Wire teardown best-effort, RX cancel keeps en coherent\n");
    l3_reset(); g_current = A; ow_up();
    CHECK("ow best-effort: line init", fam_init(F_OW) == 0 && g_rmt_pool == 6);
    g_rmt_del_rc = ESP_FAIL; g_rmt_del_tx_only = 1;
    int rc = real_bus_driver_delete(ESPM_BUS_ONEWIRE, 0);
    CHECK("ow best-effort: TX delete fails -> rc != 0 (the line gets quarantined)", rc != 0);
    CHECK("ow best-effort: the RX channel was STILL deleted (no hardware channel stranded)", g_rmt_n_del == 1 && g_rmt_pool == 7);
    g_rmt_del_rc = ESP_OK; g_rmt_del_tx_only = 0;
    /* (b) RX cancel: disable ok, enable fails */
    espm_rmt_symbol_t out[16]; size_t cnt = 16;
    l3_reset(); g_current = A; wrap_rmt_rx_init(0, P1, 1000000, 1000, 20000000);
    g_rx_mode = 1; g_rmt_en_rc = ESP_FAIL;
    CHECK("rmt_rx cancel: timeout -> -ETIMEDOUT even if the re-enable fails", wrap_rmt_rx_symbols(0, out, &cnt, 20) == -ETIMEDOUT);
    CHECK("rmt_rx cancel: s->en mirrors the disabled channel", s_rmt_rx[0].en == false && g_rc[0].en == false);
    g_rmt_en_rc = ESP_OK; g_rx_mode = 0; g_rx_ntrain = 8; for (int i = 0; i < 8; i++) g_rx_train[i] = X_WORD(10, 0, 10, 1);
    cnt = 16;
    CHECK("rmt_rx cancel: the next receive re-enables the channel and works", wrap_rmt_rx_symbols(0, out, &cnt, 50) == 0 && cnt == 8 && s_rmt_rx[0].en);
    g_rx_mode = 1; g_rmt_en_rc = ESP_FAIL; cnt = 16;
    wrap_rmt_rx_symbols(0, out, &cnt, 20);
    cnt = 16;
    CHECK("rmt_rx cancel: enable still failing at next use -> -EIO, channel never armed while disabled", wrap_rmt_rx_symbols(0, out, &cnt, 20) == -EIO && !g_rc[0].armed);
    g_rmt_en_rc = ESP_OK;
    /* 1-Wire */
    l3_reset(); g_current = A; ow_up(); fam_init(F_OW);
    g_rx_ntrain = 0; g_ow_rx_silent = 1; g_rmt_en_rc = ESP_FAIL;
    CHECK("ow cancel: a silent RX -> -EIO, rx_en mirrors the disabled channel", wrap_onewire_reset(0) == -EIO && s_ow[0].rx_en == false);
    g_rmt_en_rc = ESP_OK; g_ow_rx_silent = 0;
    CHECK("ow cancel: the next exchange re-enables RX and works", wrap_onewire_reset(0) == 1 && s_ow[0].rx_en);
}

/* ─ TWAI-RMT-OW-REUSE ─ the RX-done semaphore lives INSIDE the slot it is wiped with: a module that
 * takes over a line freed by a dead module goes through the teardown (memset of the slot),
 * and must then wait on a VALID semaphore. The host semaphore stub fails (and counts, g_sem_bad)
 * any use of a control block that was zeroed. */
static void t3_reuse(void)
{
    printf("[l3-reuse] dirty bus reclaimed by another module: the RX-done semaphore survives the teardown\n");
    espm_rmt_symbol_t out[16]; size_t cnt = 16;
    /* RMT-RX */
    l3_reset(); g_current = A; g_sem_bad = 0;
    CHECK("rmt_rx reuse: A inits the channel", fam_init(F_RMT_RX) == 0);
    espm_registry_on_module_killed("modA", NULL);            /* DIRTY: the bus waits for the teardown */
    g_del_use_real = 1; g_current = B;
    g_rx_ntrain = 8; for (int i = 0; i < 8; i++) g_rx_train[i] = X_WORD(10 + i, i & 1, 100 + i, !(i & 1));
    CHECK("rmt_rx reuse: B claims it (the real teardown ran) and receives",
          fam_init(F_RMT_RX) == 0 && g_del_calls == 1 && wrap_rmt_rx_symbols(0, out, &cnt, 50) == 0 && cnt == 8);
    CHECK("rmt_rx reuse: no use of a wiped semaphore control block", g_sem_bad == 0);
    /* 1-Wire */
    l3_reset(); g_current = A; g_sem_bad = 0; ow_up();
    CHECK("onewire reuse: A inits the line", fam_init(F_OW) == 0);
    espm_registry_on_module_killed("modA", NULL);
    g_del_use_real = 1; g_current = B;
    CHECK("onewire reuse: B claims it (the real teardown ran) and gets its presence pulse",
          fam_init(F_OW) == 0 && g_del_calls == 1 && wrap_onewire_reset(0) == 1);
    CHECK("onewire reuse: no use of a wiped semaphore control block", g_sem_bad == 0);
    g_del_use_real = 0; g_current = A;
}

/* ─ one configuration per module life ─ */
static void t3_d6(void)
{
    printf("[l3-d6] one configuration per module life\n");
    l3_reset(); g_current = A;
    CHECK("twai: first init", wrap_twai_init(0, P1, P2, 500000) == 0);
    CHECK("twai: identical re-init -> 0, nothing reinstalled, nothing torn down",
          wrap_twai_init(0, P1, P2, 500000) == 0 && g_tw_n_install == 1 && g_tw_n_uninst == 0 && g_tw_n_stop == 0);
    CHECK("twai: other bitrate -> -EBUSY, driver untouched", wrap_twai_init(0, P1, P2, 250000) == -EBUSY && g_tw_n_install == 1 && g_tw_n_uninst == 0);
    CHECK("twai: other tx pin -> -EBUSY", wrap_twai_init(0, P3, P2, 500000) == -EBUSY);
    CHECK("twai: other rx pin -> -EBUSY", wrap_twai_init(0, P1, P3, 500000) == -EBUSY);
    CHECK("twai: the running config is intact and usable after the refusals",
          g_tw[0].st == TWAI_STATE_RUNNING && s_bus.owner[ESPM_BUS_TWAI][0] == 1);
    l3_reset(); g_current = A;
    wrap_rmt_tx_init(0, P1, 1000000);
    CHECK("rmt_tx: identical re-init -> 0, no new channel", wrap_rmt_tx_init(0, P1, 1000000) == 0 && g_rmt_n_new == 1 && g_rmt_n_del == 0);
    CHECK("rmt_tx: other resolution -> -EBUSY", wrap_rmt_tx_init(0, P1, 2000000) == -EBUSY);
    CHECK("rmt_tx: other pin -> -EBUSY", wrap_rmt_tx_init(0, P3, 1000000) == -EBUSY && g_rmt_n_new == 1 && g_rmt_n_del == 0);
    l3_reset(); g_current = A;
    wrap_rmt_rx_init(0, P1, 1000000, 1000, 20000000);
    CHECK("rmt_rx: identical re-init -> 0", wrap_rmt_rx_init(0, P1, 1000000, 1000, 20000000) == 0 && g_rmt_n_new == 1);
    CHECK("rmt_rx: other min_ns -> -EBUSY", wrap_rmt_rx_init(0, P1, 1000000, 2000, 20000000) == -EBUSY);
    CHECK("rmt_rx: other max_ns -> -EBUSY", wrap_rmt_rx_init(0, P1, 1000000, 1000, 10000000) == -EBUSY);
    CHECK("rmt_rx: other resolution -> -EBUSY", wrap_rmt_rx_init(0, P1, 500000, 1000, 20000000) == -EBUSY);
    CHECK("rmt_rx: other pin -> -EBUSY, nothing deleted", wrap_rmt_rx_init(0, P3, 1000000, 1000, 20000000) == -EBUSY && g_rmt_n_del == 0);
    l3_reset(); g_current = A;
    wrap_onewire_init(0, P1);
    CHECK("onewire: identical re-init -> 0, no new channels", wrap_onewire_init(0, P1) == 0 && g_rmt_n_new == 2 && g_rmt_n_del == 0);
    CHECK("onewire: other pin -> -EBUSY, nothing deleted", wrap_onewire_init(0, P3) == -EBUSY && g_rmt_n_new == 2 && g_rmt_n_del == 0);
    /* a blocked twai_recv of the same module is the reason: the queue must survive a refused reinit */
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000);
    xSemaphoreTake(s_twai_rxl[0], 0);       /* "a thread is blocked in twai_recv" */
    CHECK("twai: a reinit with different parameters while a recv is blocked fails fast (-EBUSY) instead of destroying its queue",
          wrap_twai_init(0, P1, P2, 250000) == -EBUSY && g_tw_n_uninst == 0 && g_tw_inst[0]);
    xSemaphoreGive(s_twai_rxl[0]);
}

/* ─ espm_bus_driver_delete: no type may answer 'uninstalled' by default ─ */
static void t3_d7(void)
{
    printf("[l3-d7] espm_bus_driver_delete: no type may answer 'uninstalled' by default\n");
    l3_reset();
    int bad = 0;
    for (int t = ESPM_BUS_TYPE_COUNT; t < ESPM_BUS_TYPE_COUNT + 4; t++) if (real_bus_driver_delete(t, 0) == 0) bad++;
    CHECK("a type beyond ESPM_BUS_TYPE_COUNT is an ERROR, not success", bad == 0 && real_bus_driver_delete(-1, 0) != 0 && real_bus_driver_delete(ESPM_BUS_TYPE_COUNT, 0) == -EINVAL);
    /* every known type has its own case: it reaches ITS driver */
    l3_reset(); g_current = A; g_uart_inst[1] = 1;
    CHECK("UART reaches uart_driver_delete", real_bus_driver_delete(ESPM_BUS_UART, 1) == 0 && g_uart_del == 1);
    CHECK("I2C reaches i2c_driver_delete", real_bus_driver_delete(ESPM_BUS_I2C, 0) == 0 && g_i2c_del == 1);
    wrap_twai_init(0, P1, P2, 500000);
    CHECK("TWAI reaches twai_driver_uninstall (driver really gone)", real_bus_driver_delete(ESPM_BUS_TWAI, 0) == 0 && g_tw_n_uninst == 1 && !g_tw_inst[0] && !s_twai[0].up);
    wrap_rmt_tx_init(0, P1, 1000000);
    CHECK("RMT_TX reaches rmt_del_channel", real_bus_driver_delete(ESPM_BUS_RMT_TX, 0) == 0 && g_rmt_n_del == 1 && s_rmt_tx[0].h == NULL);
    wrap_rmt_rx_init(0, P2, 1000000, 1000, 20000000);
    CHECK("RMT_RX reaches rmt_del_channel", real_bus_driver_delete(ESPM_BUS_RMT_RX, 0) == 0 && g_rmt_n_del == 2 && s_rmt_rx[0].h == NULL);
    wrap_onewire_init(0, P3);
    CHECK("ONEWIRE reaches both of its channels", real_bus_driver_delete(ESPM_BUS_ONEWIRE, 0) == 0 && g_rmt_n_del == 4 && !s_ow[0].up);
    /* a teardown that FAILS must report it, for every TWAI/RMT/1-Wire type */
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000); g_tw_uninst_rc = ESP_FAIL;
    CHECK("TWAI: failed uninstall -> non-zero", real_bus_driver_delete(ESPM_BUS_TWAI, 0) != 0);
    l3_reset(); g_current = A; wrap_rmt_tx_init(0, P1, 1000000); g_rmt_del_rc = ESP_FAIL;
    CHECK("RMT_TX: failed delete -> non-zero", real_bus_driver_delete(ESPM_BUS_RMT_TX, 0) != 0);
    l3_reset(); g_current = A; wrap_rmt_rx_init(0, P1, 1000000, 1000, 20000000); g_rmt_dis_rc = ESP_FAIL;
    CHECK("RMT_RX: failed disable -> non-zero", real_bus_driver_delete(ESPM_BUS_RMT_RX, 0) != 0);
    l3_reset(); g_current = A; wrap_onewire_init(0, P1); g_rmt_del_rc = ESP_FAIL;
    CHECK("ONEWIRE: failed delete -> non-zero", real_bus_driver_delete(ESPM_BUS_ONEWIRE, 0) != 0);
}

/* ─ TWAI-RMT-OW-RELOCK ─ possession is re-checked AFTER the resource lock for EVERY transfer
 * syscall, not only twai_send: the bus is handed on while the
 * call waits on the lock; it must answer -EPERM and touch nothing. */
static int g_rl_op, g_rl_rc;
static void *rl_th(void *a)
{
    (void)a; g_current = A;
    uint8_t d[8] = {0}; uint32_t u = 0; size_t n = 4; int st = 0; bool b = false;
    espm_rmt_symbol_t sym[1] = {{10, 1, 10, 0}}; espm_rmt_symbol_t osy[4];
    switch (g_rl_op) {
    case 0: g_rl_rc = wrap_twai_recv(0, &u, d, &n, &b, &b, 0); break;
    case 1: g_rl_rc = wrap_twai_get_status(0, &st, &u, &u); break;
    case 2: g_rl_rc = wrap_twai_recover(0); break;
    case 3: g_rl_rc = wrap_rmt_tx_symbols(0, sym, 1, 5); break;
    case 4: g_rl_rc = wrap_rmt_rx_symbols(0, osy, &n, 5); break;
    default: g_rl_rc = wrap_onewire_reset(0); break;
    }
    return NULL;
}
static void t3_relock(void)
{
    printf("[l3-relock] possession re-checked after the resource lock, every transfer syscall\n");
    static const char *nm[6] = { "twai_recv", "twai_get_status", "twai_recover", "rmt_tx_symbols", "rmt_rx_symbols", "onewire_reset" };
    static const int fam[6] = { F_TWAI, F_TWAI, F_TWAI, F_RMT_TX, F_RMT_RX, F_OW };
    for (int op = 0; op < 6; op++) {
        l3_reset(); g_current = A; ow_up(); g_rx_mode = (fam[op] == F_OW) ? 2 : 1;
        fam_init(fam[op]);
        if (op == 2) g_tw[0].st = TWAI_STATE_BUS_OFF;       /* a mutant would start the recovery */
        SemaphoreHandle_t lk = op == 0 ? s_twai_rxl[0] : op <= 2 ? s_twai_txl[0] : op == 3 ? s_rmt_txl[0] : op == 4 ? s_rmt_rxl[0] : s_ow_lock[0];
        xSemaphoreTake(lk, 0);
        g_rl_op = op; g_rl_rc = 99;
        pthread_t t; pthread_create(&t, NULL, rl_th, NULL);
        usleep(50000);
        espm_registry_bus_release(F_TYPE[fam[op]], 0);
        xSemaphoreGive(lk);
        pthread_join(t, NULL);
        char m[112]; snprintf(m, sizeof m, "%s waiting on the lock re-checks possession after it: -EPERM, nothing touched", nm[op]);
        CHECK(m, g_rl_rc == -EPERM && g_tw_n_recov == 0 && g_rmt_n_tx == 0 && g_rmt_n_rx == 0);
    }
    /* twai_receive_v2 itself answering INVALID_STATE (driver not RUNNING): -ENETDOWN, never a quiet-bus -ETIMEDOUT */
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000);
    { uint8_t d[8]; uint32_t u; size_t n = 8; bool b;
      g_tw_rx_rc = ESP_ERR_INVALID_STATE;
      CHECK("twai_recv: driver says INVALID_STATE -> -ENETDOWN", wrap_twai_recv(0, &u, d, &n, &b, &b, 0) == -ENETDOWN);
      g_tw_rx_rc = ESP_FAIL;
      CHECK("twai_recv: any other driver error -> -EIO", wrap_twai_recv(0, &u, d, &n, &b, &b, 0) == -EIO);
      g_tw_rx_rc = ESP_OK; }
}

static void test_twai_rmt_ow(void)
{
    printf("[twai-rmt-ow] TWAI / RMT / 1-Wire (target %s)\n", TARGET_NAME);
    int used[4];
    used[0] = P1 = free_pin(used, 0);
    used[1] = P2 = free_pin(used, 1);
    used[2] = P3 = free_pin(used, 2);
    used[3] = P4 = free_pin(used, 3);
    CHECK("4 distinct usable pins", P4 >= 0 && P1 >= 0);
    t3_form();
    t3_pins();
    t3_errno_twai();
    t3_errno_rmt();
    t3_rmt_inv();
    t3_errno_ow();
    t3_ow_crc();
    t3_poss();
    t3_relock();
    t3_h1();
    t3_quar();
    t3_reuse();
    t3_medium();
    t3_d6();
    t3_d7();
}
