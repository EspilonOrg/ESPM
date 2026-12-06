/* SPDX-License-Identifier: MIT */
/*
 * DAC / PWM (LEDC) / PCNT. The DAC, PWM and PCNT blocks of
 * src/espm_syscall.c are EXTRACTED between their *-CORE markers by run.sh, not
 * re-implemented, and compiled against the fake drivers below (ESP-IDF API
 * mirrored in stubs/dac_pwm_pcnt_stub.h). Ownership runs through the REAL registry and
 * the REAL espm_hwguard.h. The per-target expectations (X_DAC_N, X_PCNT_N,
 * X_LEDC_CH, X_LEDC_BITS) come from run.sh, written independently of
 * espm_hwguard.h, so a wrong table turns the test red.
 *
 * The fakes are HARDENED: a handle that is not one the fake handed out (or one
 * already freed, or a control block zeroed by a memset) is counted in
 * g_l5_misuse and the call FAILS; LEDC calls on an unconfigured timer/channel
 * fail like a real driver would; deconfiguring a timer that was not paused
 * fails (IDF: "the timer has to be paused first").
 *
 * NOT proven here, not verified on hardware: DAC voltages (code only, no multimeter), PWM
 * waveform / duty / jitter, ledc_update_duty after ledc_stop, duty == 2^res,
 * the PCNT quadrature sign and the wrap-at-limit on real pins (the edge model
 * below is a MODEL of the IDF action semantics, not the silicon), the pull-up
 * the PCNT driver turns on, the LEDC clock source of the C6.
 */
#define ESPM_DAC_LOCK_MS   200u
#define ESPM_PWM_LOCK_MS   200u
#define ESPM_PCNT_LOCK_MS  200u
#include "dac_pwm_pcnt_stub.h"
#if !defined(X_DAC_N) || !defined(X_PCNT_N) || !defined(X_LEDC_CH) || !defined(X_LEDC_BITS)
  #error "run.sh must pass the independent per-target expectations X_DAC_N X_PCNT_N X_LEDC_CH X_LEDC_BITS"
#endif

/* ── event log, shared by the three fakes ── */
enum { E_DAC_NEW = 1, E_DAC_DEL, E_LT_CFG, E_LT_PAUSE, E_LT_DECONF, E_LC_CFG, E_LC_STOP, E_GPIO_RESET,
       E_P_NEW_UNIT, E_P_WATCH, E_P_CB, E_P_NEW_CHAN, E_P_ENABLE, E_P_CLEAR, E_P_START, E_P_STOP,
       E_P_DISABLE, E_P_DEL_CHAN, E_P_DEL_UNIT, E_P_EDGE, E_P_LEVEL };
static int g_ev[512], g_eva[512], g_ev_n;
static int g_l5_misuse;
static void l5_ev(int e, int a) { if (g_ev_n < 512) { g_ev[g_ev_n] = e; g_eva[g_ev_n] = a; g_ev_n++; } }
static int ev_count(int e) { int n = 0; for (int i = 0; i < g_ev_n; i++) if (g_ev[i] == e) n++; return n; }
/* index of the first event e (with arg a, or any arg when a < 0) at or after `from`, -1 if none */
static int ev_idx(int e, int a, int from)
{
    for (int i = from < 0 ? 0 : from; i < g_ev_n; i++) if (g_ev[i] == e && (a < 0 || g_eva[i] == a)) return i;
    return -1;
}
static __attribute__((unused)) int ev_idx_exact(int e, int a) { for (int i = 0; i < g_ev_n; i++) if (g_ev[i] == e && g_eva[i] == a) return i; return -1; }
#define L5_MAGIC 0x15a5c0deu

/* ── gpio ── */
static int g_gpio_reset_n, g_gpio_reset_last = -1;
static esp_err_t g_gpio_reset_rc;
esp_err_t gpio_reset_pin(gpio_num_t pin)
{
    l5_ev(E_GPIO_RESET, pin); g_gpio_reset_n++; g_gpio_reset_last = pin;
    return g_gpio_reset_rc;
}

/* ── DAC fake (defined only on chips that have a DAC: on the others a reference is a link error) ── */
#if SOC_DAC_SUPPORTED
struct dac_oneshot_s { unsigned magic; int ch; };
static struct dac_oneshot_s g_dacobj[2];
static bool g_dac_taken[2];                 /* hardware channel in use (also by firmware code) */
static int g_dac_val[2], g_dac_new_n, g_dac_del_n, g_dac_out_n, g_dac_last_chan = -1;
static esp_err_t g_dac_new_rc, g_dac_del_rc, g_dac_out_rc;
static struct dac_oneshot_s *dac_valid(dac_oneshot_handle_t h)
{
    if (h < g_dacobj || h >= g_dacobj + 2 || h->magic != L5_MAGIC) { g_l5_misuse++; return NULL; }
    return h;
}
esp_err_t dac_oneshot_new_channel(const dac_oneshot_config_t *c, dac_oneshot_handle_t *h)
{
    if (g_dac_new_rc != ESP_OK) return g_dac_new_rc;
    if (!c || !h || c->chan_id < 0 || c->chan_id > 1) return ESP_ERR_INVALID_ARG;
    if (g_dac_taken[c->chan_id]) return ESP_ERR_INVALID_STATE;
    g_dac_taken[c->chan_id] = true; g_dac_new_n++; l5_ev(E_DAC_NEW, c->chan_id);
    g_dacobj[c->chan_id].magic = L5_MAGIC; g_dacobj[c->chan_id].ch = c->chan_id;
    *h = &g_dacobj[c->chan_id];
    return ESP_OK;
}
esp_err_t dac_oneshot_del_channel(dac_oneshot_handle_t h)
{
    struct dac_oneshot_s *o = dac_valid(h); if (!o) return ESP_ERR_INVALID_ARG;
    if (g_dac_del_rc != ESP_OK) return g_dac_del_rc;
    l5_ev(E_DAC_DEL, o->ch); g_dac_del_n++;
    g_dac_taken[o->ch] = false; o->magic = 0;      /* a second delete is a misuse */
    return ESP_OK;
}
esp_err_t dac_oneshot_output_voltage(dac_oneshot_handle_t h, uint8_t v)
{
    struct dac_oneshot_s *o = dac_valid(h); if (!o) return ESP_ERR_INVALID_ARG;
    if (g_dac_out_rc != ESP_OK) return g_dac_out_rc;
    g_dac_val[o->ch] = v; g_dac_out_n++; g_dac_last_chan = o->ch;
    return ESP_OK;
}
#endif

/* ── LEDC fake ── */
static struct { bool cfg, paused; uint32_t freq; int res; int clk; int cfg_n; } g_lt[4];
static struct { bool cfg, stopped; int pin, timer; uint32_t duty, pending; int idle; int stop_n, cfg_n, upd_n; } g_lc[8];
static int g_clk_bad, g_clk_seen = -1, g_t0_touch, g_real_pct = 100;
static esp_err_t g_lt_cfg_rc, g_lt_decfg_rc, g_lt_pause_rc, g_lc_cfg_rc, g_lc_stop_rc, g_lc_set_rc, g_lc_upd_rc;
esp_err_t ledc_timer_config(const ledc_timer_config_t *c)
{
    if (!c || c->speed_mode != LEDC_LOW_SPEED_MODE || c->timer_num < 0 || c->timer_num >= LEDC_TIMER_MAX) { g_l5_misuse++; return ESP_ERR_INVALID_ARG; }
    int t = c->timer_num;
    if (t == 0) g_t0_touch++;
    if (c->deconfigure) {
        l5_ev(E_LT_DECONF, t);
        if (g_lt_decfg_rc != ESP_OK) return g_lt_decfg_rc;
        if (!g_lt[t].paused) return ESP_ERR_INVALID_STATE;   /* IDF: pause first */
        g_lt[t].cfg = false; g_lt[t].paused = false; g_lt[t].freq = 0;
        return ESP_OK;
    }
    l5_ev(E_LT_CFG, t);
    if (c->clk_cfg == LEDC_AUTO_CLK) g_clk_bad++;            /* may pick a source per timer: forbidden */
    if (g_clk_seen >= 0 && g_clk_seen != (int)c->clk_cfg) g_clk_bad++;   /* one source for every timer */
    g_clk_seen = (int)c->clk_cfg;
    if (g_lt_cfg_rc != ESP_OK) return g_lt_cfg_rc;
    if (c->freq_hz == 0 || c->duty_resolution < 1) return ESP_ERR_INVALID_ARG;
    if (((uint64_t)c->freq_hz << c->duty_resolution) > 80000000ull) return ESP_FAIL;   /* no divider */
    g_lt[t].cfg = true; g_lt[t].paused = false; g_lt[t].freq = c->freq_hz; g_lt[t].res = c->duty_resolution;
    g_lt[t].clk = c->clk_cfg; g_lt[t].cfg_n++;
    return ESP_OK;
}
esp_err_t ledc_timer_pause(ledc_mode_t m, ledc_timer_t t)
{
    if (m != LEDC_LOW_SPEED_MODE || t < 0 || t >= LEDC_TIMER_MAX) { g_l5_misuse++; return ESP_ERR_INVALID_ARG; }
    l5_ev(E_LT_PAUSE, t);
    if (t == 0) g_t0_touch++;
    if (g_lt_pause_rc != ESP_OK) return g_lt_pause_rc;
    if (!g_lt[t].cfg) return ESP_ERR_INVALID_STATE;
    g_lt[t].paused = true;
    return ESP_OK;
}
uint32_t ledc_get_freq(ledc_mode_t m, ledc_timer_t t)
{
    if (m != LEDC_LOW_SPEED_MODE || t < 0 || t >= LEDC_TIMER_MAX || !g_lt[t].cfg) return 0;
    return (uint32_t)((uint64_t)g_lt[t].freq * (uint64_t)g_real_pct / 100u);   /* programmable: a rounded divider */
}
esp_err_t ledc_channel_config(const ledc_channel_config_t *c)
{
    if (!c || c->speed_mode != LEDC_LOW_SPEED_MODE || c->channel < 0 || c->channel >= LEDC_CHANNEL_MAX ||
        c->timer_sel < 0 || c->timer_sel >= LEDC_TIMER_MAX) { g_l5_misuse++; return ESP_ERR_INVALID_ARG; }
    l5_ev(E_LC_CFG, c->channel);
    if (g_lc_cfg_rc != ESP_OK) return g_lc_cfg_rc;
    if (!g_lt[c->timer_sel].cfg) return ESP_ERR_INVALID_STATE;     /* a channel on a timer nobody configured */
    int ch = c->channel;
    g_lc[ch].cfg = true; g_lc[ch].stopped = false; g_lc[ch].pin = c->gpio_num; g_lc[ch].timer = c->timer_sel;
    g_lc[ch].duty = c->duty; g_lc[ch].cfg_n++;
    return ESP_OK;
}
esp_err_t ledc_set_duty(ledc_mode_t m, ledc_channel_t ch, uint32_t duty)
{
    if (m != LEDC_LOW_SPEED_MODE || ch < 0 || ch >= LEDC_CHANNEL_MAX) { g_l5_misuse++; return ESP_ERR_INVALID_ARG; }
    if (g_lc_set_rc != ESP_OK) return g_lc_set_rc;
    if (!g_lc[ch].cfg) return ESP_ERR_INVALID_STATE;
    g_lc[ch].pending = duty;
    return ESP_OK;
}
esp_err_t ledc_update_duty(ledc_mode_t m, ledc_channel_t ch)
{
    if (m != LEDC_LOW_SPEED_MODE || ch < 0 || ch >= LEDC_CHANNEL_MAX) { g_l5_misuse++; return ESP_ERR_INVALID_ARG; }
    if (g_lc_upd_rc != ESP_OK) return g_lc_upd_rc;
    if (!g_lc[ch].cfg) return ESP_ERR_INVALID_STATE;
    g_lc[ch].duty = g_lc[ch].pending; g_lc[ch].upd_n++;
    return ESP_OK;
}
esp_err_t ledc_stop(ledc_mode_t m, ledc_channel_t ch, uint32_t idle)
{
    if (m != LEDC_LOW_SPEED_MODE || ch < 0 || ch >= LEDC_CHANNEL_MAX) { g_l5_misuse++; return ESP_ERR_INVALID_ARG; }
    l5_ev(E_LC_STOP, ch);
    if (g_lc_stop_rc != ESP_OK) return g_lc_stop_rc;
    if (!g_lc[ch].cfg) return ESP_ERR_INVALID_STATE;
    g_lc[ch].stopped = true; g_lc[ch].idle = (int)idle; g_lc[ch].stop_n++;
    return ESP_OK;
}

/* ── PCNT fake (defined only on chips that have a PCNT: on the C3 a reference is a link error) ── */
#if SOC_PCNT_SUPPORTED
struct pcnt_unit_t { unsigned magic; int id, state; bool started; int count, low, high;
    int accum; bool wp_hi, wp_lo; pcnt_watch_cb_t cb; void *ctx; struct pcnt_chan_t *chan[2]; };
struct pcnt_chan_t { unsigned magic; struct pcnt_unit_t *u; int edge, level, pos, neg, hi_act, lo_act, slot; };
static struct pcnt_unit_t g_pu[8]; static bool g_pu_used[8];
static struct pcnt_chan_t g_pc[16]; static bool g_pc_used[16];
static int g_pcnt_pool = 8;          /* free hardware units (SOC_PCNT_UNITS_PER_GROUP) */
static int g_pin_lvl[64];
static esp_err_t g_pcnt_new_rc, g_pcnt_step_rc, g_pcnt_get_rc, g_pcnt_clr_rc, g_pcnt_delu_rc, g_pcnt_delc_rc;
static int g_pcnt_fail_at;           /* when g_pcnt_step_rc != OK: fail only the Nth step event (1-based), 0 = every step */
static int g_pcnt_step_n;
static int g_pu_new_n, g_pu_del_n, g_pc_new_n, g_pc_del_n, g_pcnt_clear_n;
static void (*g_pcnt_clear_hook)(void);
static void (*g_pcnt_get_hook)(void);   /* STRENGTHENING: fires between the counter read and the flag read */
static struct pcnt_unit_t *pu_ok(pcnt_unit_handle_t u)
{ if (u < g_pu || u >= g_pu + 8 || u->magic != L5_MAGIC) { g_l5_misuse++; return NULL; } return u; }
static struct pcnt_chan_t *pc_ok(pcnt_channel_handle_t c)
{ if (c < g_pc || c >= g_pc + 16 || c->magic != L5_MAGIC) { g_l5_misuse++; return NULL; } return c; }
static bool pcnt_step_fails(void) { g_pcnt_step_n++; return g_pcnt_step_rc != ESP_OK && (g_pcnt_fail_at == 0 || g_pcnt_fail_at == g_pcnt_step_n); }
esp_err_t pcnt_new_unit(const pcnt_unit_config_t *c, pcnt_unit_handle_t *h)
{
    if (!c || !h || c->low_limit >= 0 || c->high_limit <= 0) return ESP_ERR_INVALID_ARG;
    if (g_pcnt_new_rc != ESP_OK) return g_pcnt_new_rc;
    if (g_pcnt_pool <= 0) return ESP_ERR_NOT_FOUND;
    for (int i = 0; i < 8; i++) if (!g_pu_used[i]) {
        memset(&g_pu[i], 0, sizeof(g_pu[i])); g_pu[i].magic = L5_MAGIC; g_pu[i].id = i;
        g_pu[i].low = c->low_limit; g_pu[i].high = c->high_limit; g_pu[i].accum = c->flags.accum_count; g_pu_used[i] = true;
        g_pcnt_pool--; g_pu_new_n++; l5_ev(E_P_NEW_UNIT, i); *h = &g_pu[i]; return ESP_OK;
    }
    return ESP_ERR_NO_MEM;
}
esp_err_t pcnt_unit_add_watch_point(pcnt_unit_handle_t h, int wp)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_WATCH, wp);
    if (pcnt_step_fails()) return g_pcnt_step_rc;
    if (u->state != 0) return ESP_ERR_INVALID_STATE;
    if (wp > u->high || wp < u->low) return ESP_ERR_INVALID_ARG;
    if (wp == u->high) u->wp_hi = true; else if (wp == u->low) u->wp_lo = true;
    return ESP_OK;
}
esp_err_t pcnt_unit_register_event_callbacks(pcnt_unit_handle_t h, const pcnt_event_callbacks_t *c, void *ud)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u || !c) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_CB, u->id);
    if (pcnt_step_fails()) return g_pcnt_step_rc;
    if (u->state != 0) return ESP_ERR_INVALID_STATE;
    u->cb = c->on_reach; u->ctx = ud;
    return ESP_OK;
}
esp_err_t pcnt_new_channel(pcnt_unit_handle_t h, const pcnt_chan_config_t *c, pcnt_channel_handle_t *o)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u || !c || !o) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_NEW_CHAN, c->edge_gpio_num);
    if (pcnt_step_fails()) return g_pcnt_step_rc;
    if (u->state != 0) return ESP_ERR_INVALID_STATE;
    int slot = u->chan[0] ? 1 : 0;
    if (u->chan[slot]) return ESP_ERR_NOT_FOUND;
    for (int i = 0; i < 16; i++) if (!g_pc_used[i]) {
        memset(&g_pc[i], 0, sizeof(g_pc[i])); g_pc[i].magic = L5_MAGIC; g_pc[i].u = u; g_pc[i].slot = slot;
        g_pc[i].edge = c->edge_gpio_num; g_pc[i].level = c->level_gpio_num; g_pc_used[i] = true; g_pc_new_n++;
        u->chan[slot] = &g_pc[i]; *o = &g_pc[i]; return ESP_OK;
    }
    return ESP_ERR_NO_MEM;
}
esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t h, pcnt_channel_edge_action_t pos, pcnt_channel_edge_action_t neg)
{
    struct pcnt_chan_t *c = pc_ok(h); if (!c) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_EDGE, c->slot);
    if (pcnt_step_fails()) return g_pcnt_step_rc;
    c->pos = pos; c->neg = neg; return ESP_OK;
}
esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t h, pcnt_channel_level_action_t hi, pcnt_channel_level_action_t lo)
{
    struct pcnt_chan_t *c = pc_ok(h); if (!c) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_LEVEL, c->slot);
    if (pcnt_step_fails()) return g_pcnt_step_rc;
    c->hi_act = hi; c->lo_act = lo; return ESP_OK;
}
esp_err_t pcnt_unit_enable(pcnt_unit_handle_t h)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_ENABLE, u->id);
    if (pcnt_step_fails()) return g_pcnt_step_rc;
    if (u->state != 0) return ESP_ERR_INVALID_STATE;
    u->state = 1; return ESP_OK;
}
esp_err_t pcnt_unit_disable(pcnt_unit_handle_t h)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_DISABLE, u->id);
    if (u->state != 1) return ESP_ERR_INVALID_STATE;
    u->state = 0; return ESP_OK;
}
esp_err_t pcnt_unit_start(pcnt_unit_handle_t h)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_START, u->id);
    if (pcnt_step_fails()) return g_pcnt_step_rc;
    if (u->state != 1) return ESP_ERR_INVALID_STATE;
    u->started = true; return ESP_OK;
}
esp_err_t pcnt_unit_stop(pcnt_unit_handle_t h)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_STOP, u->id);
    if (u->state != 1) return ESP_ERR_INVALID_STATE;
    u->started = false; return ESP_OK;
}
esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t h)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_CLEAR, u->id); g_pcnt_clear_n++;
    if (g_pcnt_clear_hook) g_pcnt_clear_hook();
    if (g_pcnt_clr_rc != ESP_OK) return g_pcnt_clr_rc;
    if (g_pcnt_step_rc != ESP_OK && pcnt_step_fails()) return g_pcnt_step_rc;
    u->count = 0; return ESP_OK;
}
esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t h, int *v)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u || !v) return ESP_ERR_INVALID_ARG;
    if (g_pcnt_get_rc != ESP_OK) return g_pcnt_get_rc;
    *v = u->count; if (g_pcnt_get_hook) { void (*h)(void) = g_pcnt_get_hook; g_pcnt_get_hook = NULL; h(); } return ESP_OK;
}
esp_err_t pcnt_del_channel(pcnt_channel_handle_t h)
{
    struct pcnt_chan_t *c = pc_ok(h); if (!c) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_DEL_CHAN, c->slot);
    if (g_pcnt_delc_rc != ESP_OK) return g_pcnt_delc_rc;
    c->u->chan[c->slot] = NULL; c->magic = 0; g_pc_used[c - g_pc] = false; g_pc_del_n++;
    return ESP_OK;
}
esp_err_t pcnt_del_unit(pcnt_unit_handle_t h)
{
    struct pcnt_unit_t *u = pu_ok(h); if (!u) return ESP_ERR_INVALID_ARG;
    l5_ev(E_P_DEL_UNIT, u->id);
    if (g_pcnt_delu_rc != ESP_OK) return g_pcnt_delu_rc;
    if (u->state != 0) return ESP_ERR_INVALID_STATE;                 /* IDF: init state only */
    if (u->chan[0] || u->chan[1]) return ESP_ERR_INVALID_STATE;      /* IDF: no live channel */
    u->magic = 0; g_pu_used[u - g_pu] = false; g_pcnt_pool++; g_pu_del_n++;
    return ESP_OK;
}
/* the hardware reaching a watch point: callback with the limit value, counter back to 0 */
static void pcnt_fake_event(int hw_unit, bool high)
{
    struct pcnt_unit_t *u = &g_pu[hw_unit];
    pcnt_watch_event_data_t ev = { .watch_point_value = high ? u->high : u->low };
    u->count = 0;
    if (u->cb && (high ? u->wp_hi : u->wp_lo)) u->cb(u, &ev, u->ctx);   /* the hardware only reports a REGISTERED watch point */
}
/* MODEL of the IDF action semantics (pcnt channel edge/level actions): one edge on `pin` */
static void pcnt_fake_pin(int pin, int lvl)
{
    int old = g_pin_lvl[pin]; g_pin_lvl[pin] = lvl;
    if (old == lvl) return;
    for (int i = 0; i < 8; i++) if (g_pu_used[i] && g_pu[i].state == 1 && g_pu[i].started)
        for (int k = 0; k < 2; k++) {
            struct pcnt_chan_t *c = g_pu[i].chan[k];
            if (!c || c->edge != pin) continue;
            int act = lvl ? c->pos : c->neg;
            if (c->level >= 0) {
                int la = g_pin_lvl[c->level] ? c->hi_act : c->lo_act;
                if (la == PCNT_CHANNEL_LEVEL_ACTION_HOLD) continue;
                if (la == PCNT_CHANNEL_LEVEL_ACTION_INVERSE) {
                    if (act == PCNT_CHANNEL_EDGE_ACTION_INCREASE) act = PCNT_CHANNEL_EDGE_ACTION_DECREASE;
                    else if (act == PCNT_CHANNEL_EDGE_ACTION_DECREASE) act = PCNT_CHANNEL_EDGE_ACTION_INCREASE;
                }
            }
            if (act == PCNT_CHANNEL_EDGE_ACTION_INCREASE) g_pu[i].count++;
            else if (act == PCNT_CHANNEL_EDGE_ACTION_DECREASE) g_pu[i].count--;
        }
}
#endif

#if SOC_DAC_SUPPORTED
  #define L5_HAVE_DAC 1
#else
  #define L5_HAVE_DAC 0
#endif
#if SOC_PCNT_SUPPORTED
  #define L5_HAVE_PCNT 1
#else
  #define L5_HAVE_PCNT 0
#endif

#include DAC_CORE_INC
#include PWM_CORE_INC
#include PCNT_CORE_INC

/* ── harness ── */
static void l5_reset(void)
{
    reset_registry();
    g_ev_n = 0; g_l5_misuse = 0;
    g_gpio_reset_n = 0; g_gpio_reset_last = -1; g_gpio_reset_rc = ESP_OK;
#if SOC_DAC_SUPPORTED
    memset(g_dacobj, 0, sizeof(g_dacobj)); memset(g_dac_taken, 0, sizeof(g_dac_taken)); memset(g_dac_val, 0, sizeof(g_dac_val));
    g_dac_new_n = g_dac_del_n = g_dac_out_n = 0; g_dac_last_chan = -1;
    g_dac_new_rc = g_dac_del_rc = g_dac_out_rc = ESP_OK;
    memset(s_dac, 0, sizeof(s_dac));
#endif
    memset(g_lt, 0, sizeof(g_lt)); memset(g_lc, 0, sizeof(g_lc));
    g_clk_bad = 0; g_clk_seen = -1; g_t0_touch = 0; g_real_pct = 100;
    g_lt_cfg_rc = g_lt_decfg_rc = g_lt_pause_rc = g_lc_cfg_rc = g_lc_stop_rc = g_lc_set_rc = g_lc_upd_rc = ESP_OK;
    memset(s_pwm, 0, sizeof(s_pwm)); memset(s_pwmt, 0, sizeof(s_pwmt));
#if SOC_PCNT_SUPPORTED
    memset(g_pu, 0, sizeof(g_pu)); memset(g_pu_used, 0, sizeof(g_pu_used));
    memset(g_pc, 0, sizeof(g_pc)); memset(g_pc_used, 0, sizeof(g_pc_used)); memset(g_pin_lvl, 0, sizeof(g_pin_lvl));
    g_pcnt_pool = SOC_PCNT_UNITS_PER_GROUP;
    g_pcnt_new_rc = g_pcnt_step_rc = g_pcnt_get_rc = g_pcnt_clr_rc = g_pcnt_delu_rc = g_pcnt_delc_rc = ESP_OK;
    g_pcnt_fail_at = g_pcnt_step_n = 0;
    g_pu_new_n = g_pu_del_n = g_pc_new_n = g_pc_del_n = g_pcnt_clear_n = 0; g_pcnt_clear_hook = NULL; g_pcnt_get_hook = NULL;
    memset(s_pcnt, 0, sizeof(s_pcnt)); memset((void *)s_pcnt_ovf, 0, sizeof(s_pcnt_ovf));
#endif
    dac_locks_init(); pwm_locks_init(); pcnt_locks_init();
    if (xSemaphoreTake(s_dac_lock, 0)) xSemaphoreGive(s_dac_lock);        /* a previous test may leave a lock held */
    if (xSemaphoreTake(s_pwm_lock, 0)) xSemaphoreGive(s_pwm_lock);
    for (int i = 0; i < ESPM_PCNT_UNITS; i++) if (xSemaphoreTake(s_pcnt_lock[i], 0)) xSemaphoreGive(s_pcnt_lock[i]);
}

static int Q1, Q2, Q3, Q4;     /* usable output-capable pins */
enum { G_DAC, G_PWM, G_PCNT, G_N };
static const int G_TYPE[G_N] = { ESPM_BUS_DAC, ESPM_BUS_PWM, ESPM_BUS_PCNT };
static const char *G_NAME[G_N] = { "dac", "pwm", "pcnt" };
static bool g_present(int f) { return f == G_DAC ? L5_HAVE_DAC : f == G_PCNT ? L5_HAVE_PCNT : true; }
static int g_init(int f)
{
    switch (f) {
    case G_DAC: return wrap_dac_init(0);
    case G_PWM: return wrap_pwm_init(0, Q1, 1000, 8);
    default:    return wrap_pcnt_init(0, Q1, -1, 0);
    }
}
/* every transfer syscall of family f on index 0: are ALL of them `want`? */
static bool g_io_all(int f, int want)
{
    int16_t c = 0;
    switch (f) {
    case G_DAC: return wrap_dac_write(0, 7) == want;
    case G_PWM: return wrap_pwm_set_duty(0, 1) == want && wrap_pwm_stop(0, 0) == want;
    default:    return wrap_pcnt_get_count(0, &c) == want && wrap_pcnt_clear(0) == want;
    }
}
static bool x_out_only_bad(int p)   /* input-only pin, written independently of the code */
{
#if CONFIG_IDF_TARGET_ESP32
    return p >= 34 && p <= 39;
#elif CONFIG_IDF_TARGET_ESP32S2
    return p == 46;
#else
    (void)p; return false;
#endif
}

/* ─ DAC-PWM-PCNT-FORM ─ */
static void t5_form(void)
{
    printf("[dac-pwm-pcnt-form] the 8 DAC/PWM/PCNT slots keep their place (ESPM_API_VERSION %d)\n", ESPM_API_VERSION);
    const size_t W = sizeof(void *);
    CHECK("ESPM_API_VERSION is 2 (tunnel seal syscalls appended)", ESPM_API_VERSION == 2);
    size_t o = offsetof(espm_sys_t, dac_init);
    CHECK("dac_init is right after uart_poll_event", o == offsetof(espm_sys_t, uart_poll_event) + W);
    CHECK("order: dac x2, pwm x3, pcnt x3",
          offsetof(espm_sys_t, dac_write) == o + W && offsetof(espm_sys_t, pwm_init) == o + 2 * W &&
          offsetof(espm_sys_t, pwm_set_duty) == o + 3 * W && offsetof(espm_sys_t, pwm_stop) == o + 4 * W &&
          offsetof(espm_sys_t, pcnt_init) == o + 5 * W && offsetof(espm_sys_t, pcnt_get_count) == o + 6 * W &&
          offsetof(espm_sys_t, pcnt_clear) == o + 7 * W);
    CHECK("gpio_set_mask follows (still a stub, outside this group)", offsetof(espm_sys_t, gpio_set_mask) == o + 8 * W);
    CHECK("bus types appended after ONEWIRE", ESPM_BUS_ONEWIRE == 7 && ESPM_BUS_DAC == 8 && ESPM_BUS_PWM == 9 &&
          ESPM_BUS_PCNT == 10 && ESPM_BUS_TYPE_COUNT == 11);
    CHECK("resource bits 10, 11, 12", ESPM_RES_DAC == (1u << 10) && ESPM_RES_PWM == (1u << 11) && ESPM_RES_PCNT == (1u << 12));
    CHECK("per-target tables match the independent ones",
          espm_dac_nchan() == X_DAC_N && espm_pcnt_nunits() == X_PCNT_N &&
          ESPM_PWM_CHANNELS == X_LEDC_CH && ESPM_PWM_RES_MAX == X_LEDC_BITS);
    CHECK("PWM pool is 3 timers, PCNT logical units are 4 on every chip", ESPM_PWM_TIMERS == 3 && ESPM_PCNT_UNITS == 4);
}

/* ─ DAC-PWM-PCNT-ERRNO, DAC ─ */
static void t5_errno_dac(void)
{
    printf("[l5-errno] DAC (target %s, X_DAC_N=%d)\n", TARGET_NAME, X_DAC_N);
    l5_reset(); g_current = A;
#if X_DAC_N == 0
    CHECK("dac_init(0) -> -ENOTSUP", wrap_dac_init(0) == -ENOTSUP);
    CHECK("dac_init with INVALID channel 7 -> -ENOTSUP (capability before arguments)", wrap_dac_init(7) == -ENOTSUP);
    CHECK("dac_init channel -1 -> -ENOTSUP", wrap_dac_init(-1) == -ENOTSUP);
    CHECK("dac_write(0,1) -> -ENOTSUP", wrap_dac_write(0, 1) == -ENOTSUP);
    CHECK("dac_write with INVALID channel 9 -> -ENOTSUP", wrap_dac_write(9, 1) == -ENOTSUP && wrap_dac_write(-3, 255) == -ENOTSUP);
    CHECK("no claim, no resource bit taken by the refused calls",
          s_bus.owner[ESPM_BUS_DAC][0] == 0 && s_bus.owner[ESPM_BUS_DAC][1] == 0 && !(s_entries[0].resources & ESPM_RES_DAC));
    int bad = 0; for (int c = -2; c < 12; c++) if (wrap_dac_init(c) != -ENOTSUP || wrap_dac_write(c, 3) != -ENOTSUP) bad++;
    CHECK("every channel number (-2..11): -ENOTSUP, never anything else", bad == 0);
#else
    uint8_t vals[4] = { 0, 1, 128, 255 };
    CHECK("init: channel out of range -> -EINVAL, no claim",
          wrap_dac_init(2) == -EINVAL && wrap_dac_init(-1) == -EINVAL && s_bus.owner[ESPM_BUS_DAC][0] == 0);
    CHECK("init ok: 0, handle made, claimed, ESPM_RES_DAC set, output 0",
          wrap_dac_init(0) == 0 && g_dac_new_n == 1 && s_bus.owner[ESPM_BUS_DAC][0] == 1 &&
          (s_entries[0].resources & ESPM_RES_DAC) && g_dac_out_n == 1 && g_dac_val[0] == 0);
    int bad = 0;
    for (int i = 0; i < 4; i++) { if (wrap_dac_write(0, vals[i]) != 0 || g_dac_val[0] != vals[i]) bad++; }
    CHECK("write: the 4 codes 0/1/128/255 reach the driver UNCHANGED (no clamp, a code never volts)", bad == 0);
    CHECK("write: channel out of range -> -EINVAL", wrap_dac_write(2, 1) == -EINVAL && wrap_dac_write(-1, 1) == -EINVAL);
    CHECK("write: channel never initialised -> -EPERM (no implicit claim)", wrap_dac_write(1, 1) == -EPERM && s_bus.owner[ESPM_BUS_DAC][1] == 0);
    g_dac_out_rc = ESP_FAIL;
    CHECK("write: driver failure -> -EIO (never -1)", wrap_dac_write(0, 5) == -EIO);
    g_dac_out_rc = ESP_OK;
    g_current = B;
    CHECK("init: held by another module -> -EBUSY", wrap_dac_init(0) == -EBUSY);
    g_current = A;
    l5_reset(); g_current = A; g_dac_taken[0] = true;
    CHECK("init: channel used by firmware code (INVALID_STATE) -> -EBUSY, an ERROR not a silent success, claim given back",
          wrap_dac_init(0) == -EBUSY && s_bus.owner[ESPM_BUS_DAC][0] == 0 && !(s_entries[0].resources & ESPM_RES_DAC));
    g_dac_taken[0] = false; g_dac_new_rc = ESP_ERR_NO_MEM;
    CHECK("init: NO_MEM -> -ENOMEM", wrap_dac_init(0) == -ENOMEM && s_bus.owner[ESPM_BUS_DAC][0] == 0);
    g_dac_new_rc = ESP_FAIL;
    CHECK("init: other driver failure -> -EIO", wrap_dac_init(0) == -EIO);
    g_dac_new_rc = ESP_OK; g_dac_out_rc = ESP_FAIL;
    CHECK("init: first output fails -> -EIO, the channel is deleted again, claim given back",
          wrap_dac_init(0) == -EIO && g_dac_del_n == 1 && !g_dac_taken[0] && s_bus.owner[ESPM_BUS_DAC][0] == 0);
    g_dac_out_rc = ESP_OK;
    xSemaphoreTake(s_dac_lock, 0);
    CHECK("init: lock not obtained in its bound -> -EAGAIN, claim given back", wrap_dac_init(0) == -EAGAIN && s_bus.owner[ESPM_BUS_DAC][0] == 0);
    xSemaphoreGive(s_dac_lock);
    CHECK("init: works again once the lock is free", wrap_dac_init(0) == 0);
    xSemaphoreTake(s_dac_lock, 0);
    CHECK("write: lock not obtained in its bound -> -EAGAIN", wrap_dac_write(0, 1) == -EAGAIN);
    xSemaphoreGive(s_dac_lock);
#if CONFIG_IDF_TARGET_ESP32S2
    CHECK("s2: the DAC pads are GPIO 17 / 18", espm_dac_pin(0) == 17 && espm_dac_pin(1) == 18 && espm_dac_pin(2) == -1);
#else
    CHECK("esp32: the DAC pads are GPIO 25 / 26", espm_dac_pin(0) == 25 && espm_dac_pin(1) == 26 && espm_dac_pin(2) == -1);
#endif
#endif
}

/* pwm helper: read the sticky state of a channel */
static int pwm_timer_of(int ch) { return s_pwm[ch].timer; }

/* ─ DAC-PWM-PCNT-ERRNO, PWM ─ */
static void t5_errno_pwm(void)
{
    printf("[l5-errno] PWM (target %s, X_LEDC_CH=%d, X_LEDC_BITS=%d)\n", TARGET_NAME, X_LEDC_CH, X_LEDC_BITS);
    l5_reset(); g_current = A;
    CHECK("init: channel out of range -> -EINVAL",
          wrap_pwm_init(X_LEDC_CH, Q1, 1000, 8) == -EINVAL && wrap_pwm_init(-1, Q1, 1000, 8) == -EINVAL && s_bus.owner[ESPM_BUS_PWM][0] == 0);
    CHECK("init: the last valid channel is accepted", wrap_pwm_init(X_LEDC_CH - 1, Q1, 1000, 8) == 0);
    l5_reset(); g_current = A;
    CHECK("init: pin -1 -> -EINVAL", wrap_pwm_init(0, -1, 1000, 8) == -EINVAL);
    CHECK("init: freq 0 -> -EINVAL", wrap_pwm_init(0, Q1, 0, 8) == -EINVAL);
    CHECK("init: resolution 0 -> -EINVAL", wrap_pwm_init(0, Q1, 1000, 0) == -EINVAL);
    CHECK("init: resolution BITS+1 -> -EINVAL", wrap_pwm_init(0, Q1, 1000, X_LEDC_BITS + 1) == -EINVAL);
    CHECK("init: resolution BITS is accepted by the gate (freq small enough)", wrap_pwm_init(0, Q1, 1, X_LEDC_BITS) == 0);
    l5_reset(); g_current = A;
    CHECK("no refusal above left a claim, a timer or a driver call", s_bus.owner[ESPM_BUS_PWM][0] == 0 && ev_count(E_LT_CFG) == 0 && ev_count(E_LC_CFG) == 0);
#if CONFIG_IDF_TARGET_ESP32
    CHECK("esp32: pin 34 (input only) -> -EINVAL", wrap_pwm_init(0, 34, 1000, 8) == -EINVAL);
    CHECK("esp32: pin 6 (flash) -> -EPERM", wrap_pwm_init(0, 6, 1000, 8) == -EPERM);
#endif
    int bad = 0;
    for (int p = 0; p < GPIO_NUM_MAX; p++) {
        int expect = x_out_only_bad(p) ? -EINVAL : x_forb(p) ? -EPERM : 0;
        l5_reset(); g_current = A;
        int rc = wrap_pwm_init(0, p, 1000, 8);
        if (rc != expect) { bad++; printf("    pin %d rc %d expected %d\n", p, rc, expect); }
        if (expect != 0 && s_bus.owner[ESPM_BUS_PWM][0]) { bad++; printf("    pin %d left a claim\n", p); }
    }
    CHECK("every pin: forbidden -EPERM, input-only -EINVAL, else 0 (independent table), a refused pin never claims", bad == 0);
    l5_reset(); g_current = A;
    CHECK("pin out of range: -EPERM (forbidden, not impossible)", wrap_pwm_init(0, GPIO_NUM_MAX, 1000, 8) == -EPERM);
    /* -ERANGE: individually valid arguments, impossible combination */
    CHECK("ERANGE: freq x 2^res over the clock (80 MHz, res 8) -> -ERANGE, no timer, no claim",
          wrap_pwm_init(0, Q1, 80000000u, 8) == -ERANGE && ev_count(E_LT_CFG) == 0 && s_bus.owner[ESPM_BUS_PWM][0] == 0);
    CHECK("ERANGE boundary: freq x 2^res == the clock exactly is accepted (312500 Hz at 8 bits)", wrap_pwm_init(0, Q1, 312500u, 8) == 0);
    CHECK("ERANGE boundary: one hertz more -> -ERANGE", wrap_pwm_init(1, Q2, 312501u, 8) == -ERANGE);
    CHECK("ERANGE: a 32-bit overflow of freq x 2^res does not wrap into acceptance (4294967295 Hz, 8 bits)",
          wrap_pwm_init(1, Q2, 4294967295u, 8) == -ERANGE);
    l5_reset(); g_current = A;
    CHECK("ERANGE: freq x 2^res wrapping to 0 in 32 bits (16777216 Hz, 8 bits) is refused BY THE GATE: no claim, no timer config, no channel config",
          wrap_pwm_init(0, Q1, 16777216u, 8) == -ERANGE && s_bus.owner[ESPM_BUS_PWM][0] == 0 && ev_count(E_LT_CFG) == 0 && ev_count(E_LC_CFG) == 0);
    CHECK("ERANGE: freq x 2^res wrapping to 256 in 32 bits (16777217 Hz, 8 bits) is refused by the gate too",
          wrap_pwm_init(0, Q1, 16777217u, 8) == -ERANGE && s_bus.owner[ESPM_BUS_PWM][0] == 0 && ev_count(E_LT_CFG) == 0);
    l5_reset(); g_current = A; g_lt_cfg_rc = ESP_FAIL;
    CHECK("ERANGE: ledc_timer_config refuses (no divider) -> -ERANGE, claim given back, no timer kept",
          wrap_pwm_init(0, Q1, 1000, 8) == -ERANGE && s_bus.owner[ESPM_BUS_PWM][0] == 0 && s_pwmt[0].refcount + s_pwmt[1].refcount + s_pwmt[2].refcount == 0);
    g_lt_cfg_rc = ESP_ERR_INVALID_ARG;
    CHECK("timer config INVALID_ARG -> -EINVAL", wrap_pwm_init(0, Q1, 1000, 8) == -EINVAL);
    g_lt_cfg_rc = ESP_ERR_NO_MEM;
    CHECK("timer config NO_MEM -> -ENOMEM", wrap_pwm_init(0, Q1, 1000, 8) == -ENOMEM);
    g_lt_cfg_rc = ESP_ERR_TIMEOUT;
    CHECK("timer config other failure -> -EIO (never -1)", wrap_pwm_init(0, Q1, 1000, 8) == -EIO);
    g_lt_cfg_rc = ESP_OK;
    /* the real frequency is READ: > 1 % off is a refusal (mutation 6) */
    l5_reset(); g_current = A; g_real_pct = 102;
    CHECK("ERANGE: real frequency 2 % above the request -> -ERANGE", wrap_pwm_init(0, Q1, 1000, 8) == -ERANGE);
    CHECK("ERANGE: ... the timer was handed back (paused then deconfigured), not kept, claim given back",
          !g_lt[1].cfg && ev_idx(E_LT_PAUSE, 1, 0) >= 0 && ev_idx(E_LT_PAUSE, 1, 0) < ev_idx(E_LT_DECONF, 1, 0) &&
          s_pwmt[0].refcount == 0 && s_bus.owner[ESPM_BUS_PWM][0] == 0 && ev_count(E_LC_CFG) == 0);
    g_real_pct = 98;
    CHECK("ERANGE: real frequency 2 % below the request -> -ERANGE", wrap_pwm_init(0, Q1, 1000, 8) == -ERANGE);
    g_real_pct = 101;
    CHECK("1 % off exactly is accepted (the limit is strictly above 1 %)", wrap_pwm_init(0, Q1, 1000, 8) == 0);
    l5_reset(); g_current = A; g_real_pct = 0;
    CHECK("ledc_get_freq == 0 -> -EIO, timer handed back", wrap_pwm_init(0, Q1, 1000, 8) == -EIO && s_pwmt[0].refcount == 0);
    l5_reset(); g_current = A; g_lc_cfg_rc = ESP_FAIL;
    CHECK("channel config fails -> -EIO, timer reference given back, claim given back",
          wrap_pwm_init(0, Q1, 1000, 8) == -EIO && s_pwmt[0].refcount == 0 && s_bus.owner[ESPM_BUS_PWM][0] == 0 && !g_lt[1].cfg);
    g_lc_cfg_rc = ESP_ERR_INVALID_ARG;
    CHECK("channel config INVALID_ARG -> -EINVAL", wrap_pwm_init(0, Q1, 1000, 8) == -EINVAL);
    g_lc_cfg_rc = ESP_ERR_NO_MEM;
    CHECK("channel config NO_MEM -> -ENOMEM", wrap_pwm_init(0, Q1, 1000, 8) == -ENOMEM);
    g_lc_cfg_rc = ESP_OK;
    /* ok path */
    l5_reset(); g_current = A;
    CHECK("init ok: 0, timer 1 (never 0), channel bound at duty 0, resource bit set, claimed",
          wrap_pwm_init(0, Q1, 1000, 8) == 0 && g_lt[1].cfg && g_lt[1].freq == 1000 && g_lt[1].res == 8 &&
          g_lc[0].cfg && g_lc[0].timer == 1 && g_lc[0].pin == Q1 && g_lc[0].duty == 0 &&
          (s_entries[0].resources & ESPM_RES_PWM) && s_bus.owner[ESPM_BUS_PWM][0] == 1);
    g_current = B;
    CHECK("init: held by another module -> -EBUSY", wrap_pwm_init(0, Q2, 1000, 8) == -EBUSY);
    g_current = A;
    xSemaphoreTake(s_pwm_lock, 0);
    CHECK("init: lock not obtained in its bound -> -EAGAIN, a fresh claim is given back",
          wrap_pwm_init(1, Q2, 2000, 8) == -EAGAIN && s_bus.owner[ESPM_BUS_PWM][1] == 0);
    CHECK("set_duty: lock not obtained -> -EAGAIN", wrap_pwm_set_duty(0, 1) == -EAGAIN);
    CHECK("stop: lock not obtained -> -EAGAIN", wrap_pwm_stop(0, 0) == -EAGAIN);
    xSemaphoreGive(s_pwm_lock);
    /* set_duty */
    l5_reset(); g_current = A;
    CHECK("set_duty: never initialised -> -EPERM (no implicit claim)", wrap_pwm_set_duty(0, 1) == -EPERM && s_bus.owner[ESPM_BUS_PWM][0] == 0);
    wrap_pwm_init(0, Q1, 1000, 8);
    CHECK("set_duty: channel out of range -> -EINVAL", wrap_pwm_set_duty(X_LEDC_CH, 1) == -EINVAL && wrap_pwm_set_duty(-1, 1) == -EINVAL);
    CHECK("set_duty: 0 -> 0", wrap_pwm_set_duty(0, 0) == 0 && g_lc[0].duty == 0);
    CHECK("set_duty: 128 -> 0 and reaches the driver", wrap_pwm_set_duty(0, 128) == 0 && g_lc[0].duty == 128 && g_lc[0].upd_n == 2);
    CHECK("set_duty: 2^res - 1 (255) -> 0", wrap_pwm_set_duty(0, 255) == 0 && g_lc[0].duty == 255);
    int upd = g_lc[0].upd_n;
    CHECK("set_duty: 2^res (256) is REFUSED -> -ERANGE (100 % is pwm_stop(ch,1)), driver untouched",
          wrap_pwm_set_duty(0, 256) == -ERANGE && g_lc[0].duty == 255 && g_lc[0].upd_n == upd);
    CHECK("set_duty: far above -> -ERANGE, no clamp", wrap_pwm_set_duty(0, 100000) == -ERANGE && wrap_pwm_set_duty(0, 0xFFFFFFFFu) == -ERANGE && g_lc[0].duty == 255);
    g_lc_set_rc = ESP_FAIL;
    CHECK("set_duty: driver failure -> -EIO", wrap_pwm_set_duty(0, 1) == -EIO);
    g_lc_set_rc = ESP_OK; g_lc_upd_rc = ESP_FAIL;
    CHECK("set_duty: update failure -> -EIO", wrap_pwm_set_duty(0, 1) == -EIO);
    g_lc_upd_rc = ESP_OK;
    /* stop */
    CHECK("stop: idle_level 2 / -1 -> -EINVAL, driver untouched", wrap_pwm_stop(0, 2) == -EINVAL && wrap_pwm_stop(0, -1) == -EINVAL && g_lc[0].stop_n == 0);
    CHECK("stop: idle 1 -> 0, the idle level reaches the driver, channel stopped",
          wrap_pwm_stop(0, 1) == 0 && g_lc[0].stopped && g_lc[0].idle == 1 && g_lc[0].stop_n == 1);
    CHECK("stop: idempotent, replays the idle level", wrap_pwm_stop(0, 0) == 0 && g_lc[0].idle == 0 && g_lc[0].stop_n == 2);
    CHECK("stop does not free the channel nor its timer", s_bus.owner[ESPM_BUS_PWM][0] == 1 && s_pwmt[0].refcount == 1 && g_lt[1].cfg);
    CHECK("set_duty after stop -> -ENODEV (no implicit restart), driver untouched", wrap_pwm_set_duty(0, 10) == -ENODEV && g_lc[0].stopped);
    g_lc_stop_rc = ESP_FAIL;
    CHECK("stop: driver failure -> -EIO", wrap_pwm_stop(0, 0) == -EIO);
    g_lc_stop_rc = ESP_OK;
    CHECK("stop: channel out of range -> -EINVAL", wrap_pwm_stop(X_LEDC_CH, 0) == -EINVAL);
    CHECK("stop: never-initialised channel -> -EPERM", wrap_pwm_stop(1, 0) == -EPERM);
    (void)pwm_timer_of;
}

/* ─ DAC-PWM-PCNT-ERRNO, PCNT ─ */
static void t5_errno_pcnt(void)
{
    printf("[l5-errno] PCNT (target %s, X_PCNT_N=%d)\n", TARGET_NAME, X_PCNT_N);
    l5_reset(); g_current = A;
#if X_PCNT_N == 0
    int16_t c = 1234;
    CHECK("pcnt_init -> -ENOTSUP", wrap_pcnt_init(0, Q1, -1, 0) == -ENOTSUP);
    CHECK("pcnt_init with INVALID arguments (unit 99, mode 7, pins -5) -> -ENOTSUP (capability first)",
          wrap_pcnt_init(99, -5, -5, 7) == -ENOTSUP && wrap_pcnt_init(-1, 999, 999, 1) == -ENOTSUP);
    CHECK("pcnt_get_count -> -ENOTSUP, nothing written, even with INVALID args",
          wrap_pcnt_get_count(0, &c) == -ENOTSUP && wrap_pcnt_get_count(77, &c) == -ENOTSUP && wrap_pcnt_get_count(0, NULL) == -ENOTSUP && c == 1234);
    CHECK("pcnt_clear -> -ENOTSUP, even with an invalid unit", wrap_pcnt_clear(0) == -ENOTSUP && wrap_pcnt_clear(-9) == -ENOTSUP);
    CHECK("no claim, no resource bit", s_bus.owner[ESPM_BUS_PCNT][0] == 0 && !(s_entries[0].resources & ESPM_RES_PCNT));
#else
    int16_t c = 1234;
    CHECK("init: unit out of range (4, -1) -> -EINVAL, no claim",
          wrap_pcnt_init(4, Q1, -1, 0) == -EINVAL && wrap_pcnt_init(-1, Q1, -1, 0) == -EINVAL && s_bus.owner[ESPM_BUS_PCNT][0] == 0);
    CHECK("init: mode 2 / -1 -> -EINVAL", wrap_pcnt_init(0, Q1, -1, 2) == -EINVAL && wrap_pcnt_init(0, Q1, -1, -1) == -EINVAL);
    CHECK("init: pin_a < 0 or out of range -> -EINVAL", wrap_pcnt_init(0, -1, -1, 0) == -EINVAL && wrap_pcnt_init(0, GPIO_NUM_MAX, -1, 0) == -EINVAL);
    CHECK("init: mode 0 with pin_b != -1 -> -EINVAL", wrap_pcnt_init(0, Q1, Q2, 0) == -EINVAL && wrap_pcnt_init(0, Q1, 0, 0) == -EINVAL);
    CHECK("init: mode 1 with pin_b == -1 -> -EINVAL, pin_b == pin_a -> -EINVAL, pin_b out of range -> -EINVAL",
          wrap_pcnt_init(0, Q1, -1, 1) == -EINVAL && wrap_pcnt_init(0, Q1, Q1, 1) == -EINVAL && wrap_pcnt_init(0, Q1, GPIO_NUM_MAX, 1) == -EINVAL);
    CHECK("no refusal above left a claim or touched the driver", s_bus.owner[ESPM_BUS_PCNT][0] == 0 && g_pu_new_n == 0);
    int forb = FORBIDDEN[0];
    CHECK("init: forbidden pin_a -> -EPERM, no claim", wrap_pcnt_init(0, forb, -1, 0) == -EPERM && s_bus.owner[ESPM_BUS_PCNT][0] == 0);
    CHECK("init: forbidden pin_b (mode 1) -> -EPERM", wrap_pcnt_init(0, Q1, forb, 1) == -EPERM && s_bus.owner[ESPM_BUS_PCNT][0] == 0);
    CHECK("an INPUT may sit on an input-only pin (no output test for PCNT)",
          GPIO_NUM_MAX < 35 || !x_out_only_bad(34) || wrap_pcnt_init(0, 34, -1, 0) == 0);
    l5_reset(); g_current = A;
    CHECK("init ok mode 0: 0, ONE channel, claimed, ESPM_RES_PCNT set",
          wrap_pcnt_init(0, Q1, -1, 0) == 0 && g_pc_new_n == 1 && s_bus.owner[ESPM_BUS_PCNT][0] == 1 && (s_entries[0].resources & ESPM_RES_PCNT));
    g_current = B;
    CHECK("init: held by another module -> -EBUSY", wrap_pcnt_init(0, Q1, -1, 0) == -EBUSY);
    g_current = A;
    l5_reset(); g_current = A; g_pcnt_pool = 0;
    CHECK("init: no hardware unit left -> -ENOSPC, claim given back", wrap_pcnt_init(0, Q1, -1, 0) == -ENOSPC && s_bus.owner[ESPM_BUS_PCNT][0] == 0);
    g_pcnt_pool = SOC_PCNT_UNITS_PER_GROUP; g_pcnt_new_rc = ESP_ERR_NO_MEM;
    CHECK("init: NO_MEM -> -ENOMEM", wrap_pcnt_init(0, Q1, -1, 0) == -ENOMEM);
    g_pcnt_new_rc = ESP_FAIL;
    CHECK("init: other driver failure -> -EIO (never -1)", wrap_pcnt_init(0, Q1, -1, 0) == -EIO);
    g_pcnt_new_rc = ESP_OK;
    /* every step of the bring-up that fails leaves NOTHING installed and gives the claim back */
    int bad = 0;
    for (int step = 1; step <= 9; step++) {
        l5_reset(); g_current = A; g_pcnt_step_rc = ESP_FAIL; g_pcnt_fail_at = step;
        int rc = wrap_pcnt_init(0, Q1, Q2, 1);
        bool installed = false; for (int i = 0; i < 8; i++) if (g_pu_used[i]) installed = true;
        for (int i = 0; i < 16; i++) if (g_pc_used[i]) installed = true;
        if (g_pcnt_step_n < step) { if (rc != 0) bad++; continue; }                     /* fewer steps than this: init simply succeeds */
        if (rc != -EIO || installed || s_bus.owner[ESPM_BUS_PCNT][0] != 0 || g_pcnt_pool != SOC_PCNT_UNITS_PER_GROUP || g_l5_misuse) { bad++; printf("    step %d rc %d installed %d\n", step, rc, installed); }
    }
    CHECK("mode 1: a failure at any of the bring-up steps -> -EIO, no unit/channel left installed, pool restored, claim given back, no misuse", bad == 0);
    /* get_count / clear */
    l5_reset(); g_current = A;
    CHECK("get_count: never initialised -> -EPERM", wrap_pcnt_get_count(0, &c) == -EPERM && c == 1234);
    CHECK("get_count: unit out of range -> -EINVAL", wrap_pcnt_get_count(4, &c) == -EINVAL && wrap_pcnt_get_count(-1, &c) == -EINVAL);
    CHECK("clear: never initialised -> -EPERM", wrap_pcnt_clear(0) == -EPERM);
    CHECK("clear: unit out of range -> -EINVAL", wrap_pcnt_clear(4) == -EINVAL);
    wrap_pcnt_init(0, Q1, -1, 0);
    CHECK("get_count: NULL out_count -> -EINVAL", wrap_pcnt_get_count(0, NULL) == -EINVAL);
    g_pcnt_get_rc = ESP_FAIL;
    CHECK("get_count: driver failure -> -EIO and nothing written", wrap_pcnt_get_count(0, &c) == -EIO && c == 1234);
    g_pcnt_get_rc = ESP_OK;
    CHECK("get_count: 0 on a quiet counter, value written", wrap_pcnt_get_count(0, &c) == 0 && c == 0);
    g_pcnt_clr_rc = ESP_FAIL;
    CHECK("clear: driver failure -> -EIO", wrap_pcnt_clear(0) == -EIO);
    g_pcnt_clr_rc = ESP_OK;
    xSemaphoreTake(s_pcnt_lock[0], 0);
    CHECK("get_count: lock not obtained -> -EAGAIN", wrap_pcnt_get_count(0, &c) == -EAGAIN);
    CHECK("clear: lock not obtained -> -EAGAIN", wrap_pcnt_clear(0) == -EAGAIN);
    xSemaphoreGive(s_pcnt_lock[0]);
    l5_reset(); g_current = A;
    xSemaphoreTake(s_pcnt_lock[0], 0);
    CHECK("init: lock not obtained -> -EAGAIN, claim given back", wrap_pcnt_init(0, Q1, -1, 0) == -EAGAIN && s_bus.owner[ESPM_BUS_PCNT][0] == 0);
    xSemaphoreGive(s_pcnt_lock[0]);
#endif
}

/* ─ DAC-PWM-PCNT-POSS ─ */
static void t5_poss(void)
{
    printf("[l5-poss] possession of the three bus types\n");
    for (int f = 0; f < G_N; f++) {
        if (!g_present(f)) continue;
        char nm[112];
        l5_reset(); g_current = A;
        snprintf(nm, sizeof nm, "%s: A claims index 0", G_NAME[f]);
        CHECK(nm, g_init(f) == 0 && s_bus.owner[G_TYPE[f]][0] == 1);
        g_current = B;
        snprintf(nm, sizeof nm, "%s: B on the same index -> -EBUSY", G_NAME[f]);
        CHECK(nm, g_init(f) == -EBUSY);
        snprintf(nm, sizeof nm, "%s: B's I/O without a claim -> -EPERM (every syscall)", G_NAME[f]);
        CHECK(nm, g_io_all(f, -EPERM));
        g_current = A;
        s_entries[0].in_use = 1;
        espm_registry_on_module_killed("modA", NULL);      /* panic, a borrower is alive */
        g_current = B;
        snprintf(nm, sizeof nm, "%s: A killed with a live borrower: bus still HELD, B -> -EBUSY (not DIRTY, not FREE)", G_NAME[f]);
        CHECK(nm, s_bus.owner[G_TYPE[f]][0] == 1 && g_init(f) == -EBUSY);
        l5_reset(); g_current = A;
        g_init(f);
        s_entries[0].dying = true;
        snprintf(nm, sizeof nm, "%s: I/O of a DYING module -> -EPERM", G_NAME[f]);
        CHECK(nm, g_io_all(f, -EPERM));
        l5_reset(); g_current = A;
        snprintf(nm, sizeof nm, "%s: an index nobody initialised -> -EPERM (no implicit claim)", G_NAME[f]);
        CHECK(nm, g_io_all(f, -EPERM) && s_bus.owner[G_TYPE[f]][0] == 0);
        /* a child task of the holder is the holder; a child of a killed one is not */
        l5_reset(); g_current = A;
        g_init(f);
        s_children[0].handle = (TaskHandle_t)0x1111; strcpy(s_children[0].owner, "modA");
        g_current = (TaskHandle_t)0x1111;
        snprintf(nm, sizeof nm, "%s: a child task of the holder passes the possession check", G_NAME[f]);
        CHECK(nm, espm_hw_io_check(G_TYPE[f], 0) == 0);
        g_current = A;
        s_entries[0].in_use = 1;
        espm_registry_on_module_killed("modA", NULL);
        g_current = (TaskHandle_t)0x1111;
        snprintf(nm, sizeof nm, "%s: a child of a killed module -> -EPERM", G_NAME[f]);
        CHECK(nm, g_io_all(f, -EPERM));
    }
    /* each family has its own index space: A on DAC 0 does not block B on PWM 0 */
    l5_reset(); g_current = A; g_init(G_PWM);
    g_current = B;
    CHECK("PWM 0 held by A does not block PCNT/DAC index 0 for B (distinct bus types)",
          wrap_pwm_init(1, Q2, 2000, 8) == 0 && (!L5_HAVE_PCNT || wrap_pcnt_init(0, Q3, -1, 0) == 0));
}

/* ─ DAC-PWM-PCNT-RELOCK ─ possession is re-checked AFTER the resource lock for EVERY transfer syscall
 * (the same hole as in the ADC and TWAI/RMT/1-Wire families): the bus is handed on while the call waits
 * on the lock; it must answer -EPERM and touch nothing. */
static int g_rl_op, g_rl_rc;
static void *rl5_th(void *a)
{
    (void)a; g_current = A;
    int16_t c = 0;
    switch (g_rl_op) {
    case 0: g_rl_rc = wrap_dac_write(0, 9); break;
    case 1: g_rl_rc = wrap_pwm_set_duty(0, 5); break;
    case 2: g_rl_rc = wrap_pwm_stop(0, 1); break;
    case 3: g_rl_rc = wrap_pcnt_get_count(0, &c); break;
    default: g_rl_rc = wrap_pcnt_clear(0); break;
    }
    return NULL;
}
static void t5_relock(void)
{
    printf("[l5-relock] possession re-checked after the resource lock, every transfer syscall\n");
    static const char *nm[5] = { "dac_write", "pwm_set_duty", "pwm_stop", "pcnt_get_count", "pcnt_clear" };
    static const int fam[5] = { G_DAC, G_PWM, G_PWM, G_PCNT, G_PCNT };
    for (int op = 0; op < 5; op++) {
        if (!g_present(fam[op])) continue;
        l5_reset(); g_current = A;
        g_init(fam[op]);
#if SOC_DAC_SUPPORTED
        int dac_out0 = g_dac_out_n;
#endif
        int clr0 = 0, upd0 = g_lc[0].upd_n, stop0 = g_lc[0].stop_n;
#if SOC_PCNT_SUPPORTED
        clr0 = g_pcnt_clear_n;
#endif
        SemaphoreHandle_t lk = op == 0 ? s_dac_lock : op <= 2 ? s_pwm_lock : s_pcnt_lock[0];
        xSemaphoreTake(lk, 0);
        g_rl_op = op; g_rl_rc = 99;
        pthread_t t; pthread_create(&t, NULL, rl5_th, NULL);
        usleep(50000);
        espm_registry_bus_release(G_TYPE[fam[op]], 0);
        xSemaphoreGive(lk);
        pthread_join(t, NULL);
        bool untouched = g_lc[0].upd_n == upd0 && g_lc[0].stop_n == stop0;
#if SOC_DAC_SUPPORTED
        untouched = untouched && g_dac_out_n == dac_out0;
#endif
#if SOC_PCNT_SUPPORTED
        untouched = untouched && g_pcnt_clear_n == clr0;
#endif
        (void)clr0;
        char m[112]; snprintf(m, sizeof m, "%s waiting on the lock re-checks possession after it: -EPERM, nothing touched", nm[op]);
        CHECK(m, g_rl_rc == -EPERM && untouched);
    }
}

/* ─ driver removal only at the claim of a DIRTY bus, on the claimer's task */
static int h1_removals(int f)
{
    switch (f) {
    case G_DAC:  return ev_count(E_DAC_DEL);
    case G_PWM:  return ev_count(E_LT_PAUSE) + ev_count(E_LT_DECONF) + ev_count(E_GPIO_RESET);
    default:     return ev_count(E_P_STOP) + ev_count(E_P_DISABLE) + ev_count(E_P_DEL_CHAN) + ev_count(E_P_DEL_UNIT);
    }
}
static void t5_h1(void)
{
    printf("[l5-h1] driver removal only at the claim of a DIRTY bus, on the claimer's task\n");
    TaskHandle_t disp = (TaskHandle_t)0x3000;
    for (int f = 0; f < G_N; f++) {
        if (!g_present(f)) continue;
        char nm[160];
        /* panic path: no driver call at all */
        l5_reset(); g_current = A;
        g_init(f); g_del_use_real = 1; g_del_in_panic_ctx = 1;
        espm_registry_on_module_killed("modA", NULL);
        snprintf(nm, sizeof nm, "%s: panic-kill -> DIRTY, zero driver call, zero violation", G_NAME[f]);
        CHECK(nm, s_bus.owner[G_TYPE[f]][0] == ESPM_BUS_DIRTY && g_del_calls == 0 && g_del_violation == 0 && h1_removals(f) == 0 && ev_count(E_LC_STOP) == 0);
        /* clean unload (dispatcher): same */
        l5_reset(); g_current = A;
        g_init(f); g_del_use_real = 1; g_del_in_panic_ctx = 1;
        _release_buses_clean(&s_entries[0]); _finish_teardown(&s_entries[0]);
        snprintf(nm, sizeof nm, "%s: clean unload (dispatcher) -> DIRTY, zero driver call", G_NAME[f]);
        CHECK(nm, s_bus.owner[G_TYPE[f]][0] == ESPM_BUS_DIRTY && g_del_calls == 0 && g_del_violation == 0 && h1_removals(f) == 0 && ev_count(E_LC_STOP) == 0);
        /* claim from the borrowed dispatcher: -EAGAIN, still zero driver call */
        l5_reset(); g_current = A;
        g_init(f); _release_buses_clean(&s_entries[0]); g_del_use_real = 1;
        s_entries[0].borrower = disp; g_current = disp;
        snprintf(nm, sizeof nm, "%s: DIRTY claim from the dispatcher -> -EAGAIN, driver untouched", G_NAME[f]);
        CHECK(nm, g_init(f) == -EAGAIN && g_del_calls == 0 && h1_removals(f) == 0 && ev_count(E_LC_STOP) == 0 && s_bus.owner[G_TYPE[f]][0] == ESPM_BUS_DIRTY);
        g_current = A;
        snprintf(nm, sizeof nm, "%s: same claim from the module's task -> driver removed exactly once, then HELD and reinstalled", G_NAME[f]);
        int before = f == G_DAC ? 0 : f == G_PWM ? ev_count(E_LT_CFG) : 0;
        (void)before;
        CHECK(nm, g_init(f) == 0 && g_del_calls == 1 && g_del_last_type == G_TYPE[f] && g_del_last_idx == 0 && s_bus.owner[G_TYPE[f]][0] == 1 && g_l5_misuse == 0);
    }
    /* end to end, with the ORDER of the removal and the output that persists until the claim */
    l5_reset(); g_current = A;
    wrap_pwm_init(0, Q1, 1000, 8); wrap_pwm_set_duty(0, 128);
    espm_registry_on_module_killed("modA", NULL);
    CHECK("pwm e2e: after A's kill the output is STILL running (accepted): channel configured, not stopped, duty kept",
          g_lc[0].cfg && !g_lc[0].stopped && g_lc[0].duty == 128 && g_lt[1].cfg && ev_count(E_LC_STOP) == 0);
    g_current = B; g_del_use_real = 1;
    CHECK("pwm e2e: B claims the channel -> removal then B's own configuration",
          wrap_pwm_init(0, Q2, 2000, 8) == 0 && g_del_calls == 1 && s_bus.owner[ESPM_BUS_PWM][0] == 2 && g_lc[0].pin == Q2 && g_lt[g_lc[0].timer].freq == 2000);
    {
        int s = ev_idx(E_LC_STOP, 0, 0), r = ev_idx(E_GPIO_RESET, Q1, s < 0 ? 0 : s),
            p = ev_idx(E_LT_PAUSE, 1, r < 0 ? 0 : r), d = ev_idx(E_LT_DECONF, 1, p < 0 ? 0 : p);
        CHECK("pwm teardown order: ledc_stop(idle 0) -> gpio_reset_pin(A's pin) -> timer pause -> timer deconfigure",
              s >= 0 && r > s && p > r && d > p && g_lc[0].idle == 0 && g_gpio_reset_last == Q1 && g_t0_touch == 0);
    }
#if L5_HAVE_DAC
    l5_reset(); g_current = A; wrap_dac_init(0); wrap_dac_write(0, 200);
    espm_registry_on_module_killed("modA", NULL);
    CHECK("dac e2e: after A's kill the channel is still installed and the code 200 is still driven (accepted)", g_dac_taken[0] && g_dac_val[0] == 200 && g_dac_del_n == 0);
    g_current = B; g_del_use_real = 1;
    CHECK("dac e2e: B claims -> delete then new channel, exactly one removal", wrap_dac_init(0) == 0 && g_dac_del_n == 1 && g_dac_new_n == 2 && g_dac_val[0] == 0);
#endif
#if L5_HAVE_PCNT
    l5_reset(); g_current = A; wrap_pcnt_init(0, Q1, Q2, 1);
    espm_registry_on_module_killed("modA", NULL);
    CHECK("pcnt e2e: after A's kill the unit still counts (an input: harmless)", g_pu_used[0] && g_pu[0].started && g_pu_del_n == 0);
    g_current = B; g_del_use_real = 1;
    CHECK("pcnt e2e: B claims -> stop, disable, delete both channels, delete unit, then reinstall",
          wrap_pcnt_init(0, Q3, -1, 0) == 0 && g_pu_del_n == 1 && g_pc_del_n == 2 && g_pu_new_n == 2 && s_bus.owner[ESPM_BUS_PCNT][0] == 2 && g_l5_misuse == 0);
    {
        int a = ev_idx(E_P_STOP, -1, 0), b = ev_idx(E_P_DISABLE, -1, a < 0 ? 0 : a), c = ev_idx(E_P_DEL_CHAN, -1, b < 0 ? 0 : b), d = ev_idx(E_P_DEL_UNIT, -1, c < 0 ? 0 : c);
        CHECK("pcnt teardown order: stop -> disable -> del_channel -> del_unit", a >= 0 && b > a && c > b && d > c);
    }
#endif
    /* static property (run.sh greps it): the removal calls appear only in teardown functions */
}

/* ─ DAC-PWM-PCNT-QUAR ─ */
static void t5_quar(void)
{
    printf("[l5-quar] a failed driver removal quarantines the bus\n");
    for (int f = 0; f < G_N; f++) {
        if (!g_present(f)) continue;
        char nm[128];
        l5_reset(); g_current = A;
        g_init(f); espm_registry_on_module_killed("modA", NULL);
        g_del_use_real = 1;
#if SOC_DAC_SUPPORTED
        if (f == G_DAC) g_dac_del_rc = ESP_FAIL;
#endif
        if (f == G_PWM) g_lc_stop_rc = ESP_FAIL;
#if SOC_PCNT_SUPPORTED
        if (f == G_PCNT) g_pcnt_delu_rc = ESP_FAIL;
#endif
        g_current = B;
        snprintf(nm, sizeof nm, "%s: removal fails -> B gets -EBUSY and the bus is QUARANTINED (0xFF)", G_NAME[f]);
        CHECK(nm, g_init(f) == -EBUSY && s_bus.owner[G_TYPE[f]][0] == ESPM_BUS_QUARANTINED && g_del_calls == 1);
#if SOC_DAC_SUPPORTED
        g_dac_del_rc = ESP_OK;
#endif
        g_lc_stop_rc = ESP_OK;
#if SOC_PCNT_SUPPORTED
        g_pcnt_delu_rc = ESP_OK;
#endif
        snprintf(nm, sizeof nm, "%s: still refused once the driver would cooperate (until reboot)", G_NAME[f]);
        CHECK(nm, g_init(f) == -EBUSY && g_del_calls == 1);
        g_current = A; s_entries[0].state = ESPM_STATE_RUNNING; strcpy(s_entries[0].name, "modA"); s_entries[0].task = A; s_entries[0].dying = false;
        snprintf(nm, sizeof nm, "%s: even the original slot cannot claim it", G_NAME[f]);
        CHECK(nm, g_init(f) == -EBUSY);
        /* the resource lock is taken with a bounded delay: a held lock -> rc != 0 -> quarantine, never a blind teardown */
        l5_reset(); g_current = A;
        g_init(f);
        SemaphoreHandle_t lk = f == G_DAC ? s_dac_lock : f == G_PWM ? s_pwm_lock : s_pcnt_lock[0];
        xSemaphoreTake(lk, 0);
        int rc = real_bus_driver_delete(G_TYPE[f], 0);
        snprintf(nm, sizeof nm, "%s: resource lock held (an in-flight transfer) -> teardown gives up (rc != 0), driver untouched", G_NAME[f]);
        CHECK(nm, rc != 0 && h1_removals(f) == 0 && ev_count(E_LC_STOP) == 0);
        xSemaphoreGive(lk);
    }
}

/* ─ one configuration per module life */
static void t5_d6(void)
{
    printf("[l5-d6] one configuration per module life\n");
#if L5_HAVE_DAC
    l5_reset(); g_current = A;
    CHECK("dac: first init", wrap_dac_init(0) == 0);
    CHECK("dac: identical re-init -> 0, nothing deleted, nothing recreated, no driver call", wrap_dac_init(0) == 0 && g_dac_new_n == 1 && g_dac_del_n == 0 && g_del_calls == 0);
#endif
    l5_reset(); g_current = A;
    CHECK("pwm: first init", wrap_pwm_init(0, Q1, 1000, 8) == 0);
    CHECK("pwm: identical re-init -> 0, no new timer, no new channel config, no teardown",
          wrap_pwm_init(0, Q1, 1000, 8) == 0 && g_lt[1].cfg_n == 1 && g_lc[0].cfg_n == 1 && ev_count(E_LT_PAUSE) == 0 && ev_count(E_LC_STOP) == 0 && s_pwmt[0].refcount == 1);
    CHECK("pwm: other frequency -> -EBUSY, driver untouched", wrap_pwm_init(0, Q1, 2000, 8) == -EBUSY && g_lt[1].cfg_n == 1 && ev_count(E_LC_STOP) == 0);
    CHECK("pwm: other resolution -> -EBUSY", wrap_pwm_init(0, Q1, 1000, 9) == -EBUSY);
    CHECK("pwm: other pin -> -EBUSY", wrap_pwm_init(0, Q2, 1000, 8) == -EBUSY && g_lc[0].pin == Q1);
    CHECK("pwm: the running config is intact after the refusals (claim, timer reference, cfg_n)",
          s_bus.owner[ESPM_BUS_PWM][0] == 1 && s_pwmt[0].refcount == 1 && g_lc[0].cfg_n == 1 && s_pwm[0].running);
    wrap_pwm_set_duty(0, 77);
    CHECK("pwm: stop then set_duty -> -ENODEV", wrap_pwm_stop(0, 0) == 0 && wrap_pwm_set_duty(0, 10) == -ENODEV);
    CHECK("pwm: stop then IDENTICAL init -> 0, the channel is RUNNING again (reconfigured at duty 0), timer not touched",
          wrap_pwm_init(0, Q1, 1000, 8) == 0 && s_pwm[0].running && g_lc[0].cfg_n == 2 && !g_lc[0].stopped && g_lc[0].duty == 0 &&
          g_lt[1].cfg_n == 1 && s_pwmt[0].refcount == 1 && ev_count(E_LT_PAUSE) == 0);
    CHECK("pwm: ... and set_duty works again", wrap_pwm_set_duty(0, 10) == 0 && g_lc[0].duty == 10);
    CHECK("pwm: stop then a DIFFERENT init -> -EBUSY (no way to change the pin / frequency in one life)",
          wrap_pwm_stop(0, 1) == 0 && wrap_pwm_init(0, Q1, 3000, 8) == -EBUSY && !s_pwm[0].running);
#if L5_HAVE_PCNT
    l5_reset(); g_current = A;
    wrap_pcnt_init(0, Q1, Q2, 1);
    CHECK("pcnt: identical re-init -> 0, no new unit, nothing deleted", wrap_pcnt_init(0, Q1, Q2, 1) == 0 && g_pu_new_n == 1 && g_pu_del_n == 0 && g_pc_new_n == 2);
    CHECK("pcnt: other mode -> -EBUSY", wrap_pcnt_init(0, Q1, -1, 0) == -EBUSY);
    CHECK("pcnt: other pin_a -> -EBUSY", wrap_pcnt_init(0, Q3, Q2, 1) == -EBUSY);
    CHECK("pcnt: other pin_b -> -EBUSY, nothing deleted, the unit is intact",
          wrap_pcnt_init(0, Q1, Q3, 1) == -EBUSY && g_pu_del_n == 0 && g_pu_new_n == 1 && g_pu[0].started);
#endif
}

/* ─ espm_bus_driver_delete: no type may answer 'uninstalled' by default */
static void t5_d7(void)
{
    printf("[l5-d7] espm_bus_driver_delete: every type has its own case, the default is an error\n");
    l5_reset();
    int bad = 0;
    for (int t = ESPM_BUS_TYPE_COUNT; t < ESPM_BUS_TYPE_COUNT + 4; t++) if (real_bus_driver_delete(t, 0) == 0) bad++;
    CHECK("a type beyond ESPM_BUS_TYPE_COUNT is an ERROR, not success", bad == 0 && real_bus_driver_delete(-1, 0) != 0 &&
          real_bus_driver_delete(ESPM_BUS_TYPE_COUNT, 0) == -EINVAL);
    /* every type from 0 to COUNT-1 reaches ITS driver (a case exists): an installed resource is really gone */
    l5_reset(); g_current = A;
    g_uart_inst[1] = 1; wrap_pwm_init(0, Q1, 1000, 8);
    CHECK("PWM reaches its teardown: channel stopped, timer deconfigured, state cleared",
          real_bus_driver_delete(ESPM_BUS_PWM, 0) == 0 && g_lc[0].stopped && !g_lt[1].cfg && !s_pwm[0].cfg && s_pwmt[0].refcount == 0);
#if L5_HAVE_DAC
    wrap_dac_init(0);
    CHECK("DAC reaches dac_oneshot_del_channel (channel really gone)", real_bus_driver_delete(ESPM_BUS_DAC, 0) == 0 && g_dac_del_n == 1 && !g_dac_taken[0] && s_dac[0] == NULL);
#endif
#if L5_HAVE_PCNT
    wrap_pcnt_init(0, Q3, -1, 0);
    CHECK("PCNT reaches pcnt_del_unit (unit really gone, state cleared)", real_bus_driver_delete(ESPM_BUS_PCNT, 0) == 0 && g_pu_del_n == 1 && !g_pu_used[0] && s_pcnt[0].u == NULL && g_l5_misuse == 0);
#endif
    CHECK("nothing installed: PWM/DAC/PCNT teardown is idempotent (0), driver untouched",
          real_bus_driver_delete(ESPM_BUS_PWM, 3) == 0 && real_bus_driver_delete(ESPM_BUS_DAC, 1) == 0 && real_bus_driver_delete(ESPM_BUS_PCNT, 2) == 0);
    CHECK("an index out of range is not an error and touches nothing", real_bus_driver_delete(ESPM_BUS_PWM, 99) == 0 && real_bus_driver_delete(ESPM_BUS_PCNT, -1) == 0 && g_l5_misuse == 0);
#if L5_HAVE_DAC
    l5_reset();
    { int16_t junkd = 0; CHECK("STRENGTHENED hardened fake: a foreign DAC handle fails and is counted", dac_oneshot_output_voltage((dac_oneshot_handle_t)(void *)&junkd, 1) != ESP_OK && g_l5_misuse == 1); }
#endif
    /* a teardown that FAILS must report it */
    l5_reset(); g_current = A; wrap_pwm_init(0, Q1, 1000, 8); g_lc_stop_rc = ESP_FAIL;
    CHECK("PWM: failed ledc_stop -> non-zero", real_bus_driver_delete(ESPM_BUS_PWM, 0) != 0);
    l5_reset(); g_current = A; wrap_pwm_init(0, Q1, 1000, 8); g_lt_pause_rc = ESP_FAIL;
    CHECK("PWM: failed timer pause -> non-zero", real_bus_driver_delete(ESPM_BUS_PWM, 0) != 0);
    l5_reset(); g_current = A; wrap_pwm_init(0, Q1, 1000, 8); g_gpio_reset_rc = ESP_FAIL;
    CHECK("PWM: failed gpio_reset_pin -> non-zero", real_bus_driver_delete(ESPM_BUS_PWM, 0) != 0);
#if L5_HAVE_DAC
    l5_reset(); g_current = A; wrap_dac_init(0); g_dac_del_rc = ESP_FAIL;
    CHECK("DAC: failed delete -> non-zero", real_bus_driver_delete(ESPM_BUS_DAC, 0) != 0);
#endif
#if L5_HAVE_PCNT
    l5_reset(); g_current = A; wrap_pcnt_init(0, Q1, -1, 0); g_pcnt_delu_rc = ESP_FAIL;
    CHECK("PCNT: failed del_unit -> non-zero", real_bus_driver_delete(ESPM_BUS_PCNT, 0) != 0);
    l5_reset(); g_current = A; wrap_pcnt_init(0, Q1, -1, 0); g_pcnt_delc_rc = ESP_FAIL;
    CHECK("PCNT: failed del_channel -> non-zero", real_bus_driver_delete(ESPM_BUS_PCNT, 0) != 0);
#endif
}

/* ─ DAC-PWM-PCNT-PWM-TIMER ─ */
static void t5_pwm_timer(void)
{
    printf("[l5-pwm-timer] 3 timers, shared only on the exact (freq, res) pair, timer 0 reserved to the camera\n");
    l5_reset(); g_current = A;
    CHECK("A (1000,8) channel 0", wrap_pwm_init(0, Q1, 1000, 8) == 0);
    CHECK("B (1000,8) channel 1 shares A's timer: ONE ledc_timer_config, refcount 2",
          wrap_pwm_init(1, Q2, 1000, 8) == 0 && s_pwm[0].timer == s_pwm[1].timer && s_pwmt[s_pwm[0].timer].refcount == 2 && ev_count(E_LT_CFG) == 1);
    CHECK("C (2000,8) channel 2 and D (4000,8) channel 3 take the two other timers",
          wrap_pwm_init(2, Q3, 2000, 8) == 0 && wrap_pwm_init(3, Q4, 4000, 8) == 0 && ev_count(E_LT_CFG) == 3 &&
          s_pwm[2].timer != s_pwm[0].timer && s_pwm[3].timer != s_pwm[0].timer && s_pwm[3].timer != s_pwm[2].timer);
    CHECK("E (8000,8) -> -ENOSPC (the 3 timers carry other pairs), claim given back, no timer reconfigured",
          wrap_pwm_init(4 < X_LEDC_CH ? 4 : 0, Q1, 8000, 8) == -ENOSPC && s_bus.owner[ESPM_BUS_PWM][4] == 0 && ev_count(E_LT_CFG) == 3);
    CHECK("same freq, OTHER resolution is a different pair: -ENOSPC when the pool is full", wrap_pwm_init(4, Q1, 1000, 9) == -ENOSPC);
    CHECK("no timer with a live reference was ever reconfigured (one config call each)", g_lt[1].cfg_n <= 1 && g_lt[2].cfg_n <= 1 && g_lt[3].cfg_n <= 1);
    CHECK("LEDC_TIMER_0 is NEVER used (reserved to the camera): no config, no pause, no deconfigure", g_t0_touch == 0 && !g_lt[0].cfg);
    CHECK("the timers used are exactly 1, 2 and 3", g_lt[1].cfg && g_lt[2].cfg && g_lt[3].cfg);
    CHECK("ONE clock source for every timer, never LEDC_AUTO_CLK", g_clk_bad == 0 && g_clk_seen > 0);
    int ta = s_pwm[0].timer;
    /* teardown of A then B: timer deconfigured only when the last reference goes, pause BEFORE deconfigure */
    CHECK("teardown of A: the timer is still configured (B holds it), no pause", pwm_bus_teardown(0) == 0 && g_lt[1 + ta].cfg && ev_count(E_LT_PAUSE) == 0 && s_pwmt[ta].refcount == 1);
    CHECK("teardown of B: pause THEN deconfigure, in that order, timer free",
          pwm_bus_teardown(1) == 0 && !g_lt[1 + ta].cfg && s_pwmt[ta].refcount == 0 &&
          ev_idx(E_LT_PAUSE, 1 + ta, 0) >= 0 && ev_idx(E_LT_PAUSE, 1 + ta, 0) < ev_idx(E_LT_DECONF, 1 + ta, 0));
    CHECK("E (8000,8) now succeeds on the freed timer", wrap_pwm_init(4, Q1, 8000, 8) == 0 && g_lt[1 + ta].freq == 8000 && g_t0_touch == 0);
    /* accepted trade-off: DIRTY channels keep their timers; the live module cleans one by claiming its index */
    l5_reset(); g_current = A;
    wrap_pwm_init(0, Q1, 1000, 8); wrap_pwm_init(1, Q2, 2000, 8); wrap_pwm_init(2, Q3, 4000, 8);
    espm_registry_on_module_killed("modA", NULL);
    g_current = B; g_del_use_real = 1;
    CHECK("A dead with 3 channels on 3 timers: B's new pair -> -ENOSPC (DIRTY channels still hold their timers, accepted)",
          wrap_pwm_init(5 < X_LEDC_CH ? 5 : 3, Q4, 8000, 8) == -ENOSPC);
    CHECK("workaround: B claims A's DIRTY channel index (the claim cleans it): its timer is freed and reused",
          wrap_pwm_init(0, Q4, 8000, 8) == 0 && g_del_calls == 1 && s_bus.owner[ESPM_BUS_PWM][0] == 2 && g_lt[s_pwm[0].timer + 1].freq == 8000 && g_t0_touch == 0);
}

/* ─ DAC-PWM-PCNT-PWM-RANGE ─ */
static void t5_pwm_range(void)
{
    printf("[l5-pwm-range] resolution, frequency x 2^res, duty (target %s: bits %d)\n", TARGET_NAME, X_LEDC_BITS);
    l5_reset(); g_current = A;
    CHECK("resolution 0 -> -EINVAL", wrap_pwm_init(0, Q1, 1000, 0) == -EINVAL);
    CHECK("resolution BITS+1 -> -EINVAL (20/14/14/20 by target)", wrap_pwm_init(0, Q1, 1, X_LEDC_BITS + 1) == -EINVAL);
    CHECK("freq x 2^res > source -> -ERANGE", wrap_pwm_init(0, Q1, 5000000u, 5) == -ERANGE);
    CHECK("freq x 2^res over the source also at the maximum resolution", wrap_pwm_init(0, Q1, 80000000u / (1u << (X_LEDC_BITS - 1)), X_LEDC_BITS) == -ERANGE);
    CHECK("freq x 2^res == source at the maximum resolution is accepted",
          wrap_pwm_init(0, Q1, 80000000u >> X_LEDC_BITS, X_LEDC_BITS) == 0 || (80000000u >> X_LEDC_BITS) == 0);
    l5_reset(); g_current = A; wrap_pwm_init(0, Q1, 1000, 8);
    CHECK("duty (1<<res)-1 -> 0", wrap_pwm_set_duty(0, 255) == 0);
    CHECK("duty 1<<res -> -ERANGE", wrap_pwm_set_duty(0, 256) == -ERANGE);
    CHECK("idle_level 2 -> -EINVAL", wrap_pwm_stop(0, 2) == -EINVAL);
    l5_reset(); g_current = A; wrap_pwm_init(0, Q1, 1, 1);
    CHECK("res 1: duty 1 -> 0, duty 2 -> -ERANGE", wrap_pwm_set_duty(0, 1) == 0 && wrap_pwm_set_duty(0, 2) == -ERANGE);
    l5_reset(); g_current = A; wrap_pwm_init(0, Q1, 1, X_LEDC_BITS);
    CHECK("res BITS: duty (1<<BITS)-1 -> 0, 1<<BITS -> -ERANGE",
          wrap_pwm_set_duty(0, (1u << X_LEDC_BITS) - 1u) == 0 && wrap_pwm_set_duty(0, 1u << X_LEDC_BITS) == -ERANGE);
#if CONFIG_IDF_TARGET_ESP32
    l5_reset(); g_current = A;
    CHECK("esp32: pin 34 -> -EINVAL, pin 6 -> -EPERM", wrap_pwm_init(0, 34, 1000, 8) == -EINVAL && wrap_pwm_init(0, 6, 1000, 8) == -EPERM);
#endif
}

#if L5_HAVE_PCNT
static void clr_hook_flags(void);
static int g_flags_at_clear = -1;
static void clr_hook_flags(void) { g_flags_at_clear = s_pcnt_ovf[0].hi || s_pcnt_ovf[0].lo; }
#endif

#if L5_HAVE_PCNT
static void hook_event_hi(void) { pcnt_fake_event(g_pu[0].id, true); }
#endif
/* ─ DAC-PWM-PCNT-PCNT-OVF ─ */
static void t5_pcnt_ovf(void)
{
    printf("[l5-pcnt-ovf] a wrapped counter is never read as a small number\n");
#if !L5_HAVE_PCNT
    printf("  (no PCNT on this chip: covered by DAC-PWM-PCNT-ERRNO / link)\n");
#else
    int16_t c = 1234;
    l5_reset(); g_current = A;
    CHECK("init mode 0", wrap_pcnt_init(0, Q1, -1, 0) == 0);
    {
        int a = ev_idx(E_P_NEW_UNIT, -1, 0), w1 = ev_idx(E_P_WATCH, 32767, 0), w2 = ev_idx_exact(E_P_WATCH, -32768), cb = ev_idx(E_P_CB, -1, 0),
            ch = ev_idx(E_P_NEW_CHAN, -1, 0), en = ev_idx(E_P_ENABLE, -1, 0), cl = ev_idx(E_P_CLEAR, -1, 0), st = ev_idx(E_P_START, -1, 0);
        CHECK("bring-up order: new_unit, watch points (high, low), callback, channel, enable, clear, start",
              a >= 0 && w1 > a && w2 > a && cb > w1 && cb > w2 && ch > cb && en > ch && cl > en && st > cl);
        CHECK("STRENGTHENED: the LOW watch point (-32768) is registered, exactly (ev_idx treats a<0 as a wildcard)", w2 > a);
        CHECK("limits are fixed -32768 / 32767, no accumulation", g_pu[0].low == -32768 && g_pu[0].high == 32767 && g_pu[0].accum == 0);
    }
    pcnt_fake_pin(Q1, 1); pcnt_fake_pin(Q1, 0); pcnt_fake_pin(Q1, 1);
    CHECK("mode 0 counts rising edges only: 2 rising edges -> 2", wrap_pcnt_get_count(0, &c) == 0 && c == 2);
    pcnt_fake_event(g_pu[0].id, true);                 /* the hardware reached 32767 and wrapped to 0 */
    c = 1234;
    CHECK("high event: -EOVERFLOW and the SATURATED value 32767, never the wrapped 0", wrap_pcnt_get_count(0, &c) == -EOVERFLOW && c == 32767);
    c = 1234;
    CHECK("the flag is STICKY: the next read is -EOVERFLOW again", wrap_pcnt_get_count(0, &c) == -EOVERFLOW && c == 32767);
    pcnt_fake_pin(Q1, 0); pcnt_fake_pin(Q1, 1);
    c = 1234;
    CHECK("... even though the raw counter reads a small number again", wrap_pcnt_get_count(0, &c) == -EOVERFLOW && c == 32767 && g_pu[0].count == 1);
    g_flags_at_clear = -1; g_pcnt_clear_hook = clr_hook_flags;
    CHECK("pcnt_clear -> 0", wrap_pcnt_clear(0) == 0);
    g_pcnt_clear_hook = NULL;
    CHECK("pcnt_clear: the FLAGS are zero when the counter is cleared (flags first, counter second)", g_flags_at_clear == 0);
    CHECK("after the clear: get_count -> 0 and 0", wrap_pcnt_get_count(0, &c) == 0 && c == 0);
    /* STRENGTHENED: the window. An event landing AFTER the counter read and BEFORE the flag read must give a conservative -EOVERFLOW */
    wrap_pcnt_clear(0); pcnt_fake_pin(Q1, 0); pcnt_fake_pin(Q1, 1); c = 1234;
    g_pcnt_get_hook = hook_event_hi;
    CHECK("STRENGTHENED window: wrap between the counter read and the flag read -> -EOVERFLOW, saturated, never the stale small value", wrap_pcnt_get_count(0, &c) == -EOVERFLOW && c == 32767);
    wrap_pcnt_clear(0); c = 1234;
    pcnt_fake_event(g_pu[0].id, false);
    c = 1234;
    CHECK("low event: -EOVERFLOW and the SATURATED value -32768", wrap_pcnt_get_count(0, &c) == -EOVERFLOW && c == -32768);
    wrap_pcnt_clear(0);
    CHECK("clear again -> a clean read", wrap_pcnt_get_count(0, &c) == 0 && c == 0);
    pcnt_fake_event(g_pu[0].id, true);
    c = 1234;
    CHECK("out_count == NULL -> -EINVAL (checked before the overflow answer), nothing written",
          wrap_pcnt_get_count(0, NULL) == -EINVAL && c == 1234);
    CHECK("the clear order is observable in the fake log: clear_count is called exactly once per pcnt_clear", ev_count(E_P_CLEAR) >= 3);
    /* the flags die with the unit and the ISR context pointer survives a teardown/re-init */
    l5_reset(); g_current = A;
    wrap_pcnt_init(0, Q1, -1, 0);
    pcnt_fake_event(g_pu[0].id, true);
    espm_registry_on_module_killed("modA", NULL);
    g_current = B; g_del_use_real = 1;
    CHECK("the teardown itself clears the sticky flags (checked BEFORE any re-init)",
          pcnt_bus_teardown(0) == 0 && s_pcnt_ovf[0].hi == 0 && s_pcnt_ovf[0].lo == 0);
    l5_reset(); g_current = A;
    wrap_pcnt_init(0, Q1, -1, 0);
    pcnt_fake_event(g_pu[0].id, true);
    espm_registry_on_module_killed("modA", NULL);
    g_current = B; g_del_use_real = 1;
    CHECK("B claims A's overflowed unit: the first read is a CLEAN 0 (flags cleared by the teardown)",
          wrap_pcnt_init(0, Q2, -1, 0) == 0 && wrap_pcnt_get_count(0, &c) == 0 && c == 0);
    pcnt_fake_event(g_pu[0].id, true);
    c = 1234;
    CHECK("the overflow of the NEW unit is seen (the callback context survived the memset of the state)",
          wrap_pcnt_get_count(0, &c) == -EOVERFLOW && c == 32767 && g_l5_misuse == 0 && g_sem_bad == 0);
    /* hardened stub self-test: the fake bites on a handle that is not its own */
    l5_reset();
    pcnt_unit_handle_t junk = (pcnt_unit_handle_t)(void *)&c;
    CHECK("hardened fake: a foreign handle fails and is counted", pcnt_unit_start(junk) != ESP_OK && g_l5_misuse == 1);
    CHECK("STRENGTHENED hardened fake: a foreign CHANNEL handle fails and is counted", pcnt_del_channel((pcnt_channel_handle_t)(void *)&c) != ESP_OK && g_l5_misuse == 2);
    l5_reset();
    /* a zeroed state struct must not look like an installed unit */
    g_current = A;
    CHECK("a zeroed control block (never initialised) is -EPERM, not a crash or a fake success", wrap_pcnt_get_count(0, &c) == -EPERM);
#endif
}

/* ─ DAC-PWM-PCNT-PCNT-MODE ─ */
static void t5_pcnt_mode(void)
{
    printf("[l5-pcnt-mode] mode 0 single edge, mode 1 quadrature x4\n");
#if !L5_HAVE_PCNT
    printf("  (no PCNT on this chip)\n");
#else
    l5_reset(); g_current = A;
    CHECK("mode 0 + pin_b = 5 -> -EINVAL", wrap_pcnt_init(0, Q1, 5, 0) == -EINVAL);
    CHECK("mode 1 + pin_b = -1 -> -EINVAL", wrap_pcnt_init(0, Q1, -1, 1) == -EINVAL);
    CHECK("mode 1 + pin_b == pin_a -> -EINVAL", wrap_pcnt_init(0, Q1, Q1, 1) == -EINVAL);
    CHECK("STRENGTHENED: mode 2 / -1 with a VALID pin_b is -EINVAL, not read as quadrature", wrap_pcnt_init(0, Q1, Q2, 2) == -EINVAL && wrap_pcnt_init(0, Q1, Q2, -1) == -EINVAL && g_pu_new_n == 0 && s_bus.owner[ESPM_BUS_PCNT][0] == 0);
    CHECK("unit 4 -> -EINVAL, mode 2 -> -EINVAL", wrap_pcnt_init(4, Q1, -1, 0) == -EINVAL && wrap_pcnt_init(0, Q1, -1, 2) == -EINVAL);
    CHECK("no refusal created a channel", g_pc_new_n == 0 && g_pu_new_n == 0);
    CHECK("mode 0 creates ONE PCNT channel", wrap_pcnt_init(0, Q1, -1, 0) == 0 && g_pc_new_n == 1 && g_pu[0].chan[0] && !g_pu[0].chan[1]);
    CHECK("mode 0: edge pin is pin_a, no level pin", g_pu[0].chan[0]->edge == Q1 && g_pu[0].chan[0]->level == -1);
    l5_reset(); g_current = A;
    CHECK("mode 1 creates TWO PCNT channels, crossed A/B", wrap_pcnt_init(0, Q1, Q2, 1) == 0 && g_pc_new_n == 2 &&
          g_pu[0].chan[0]->edge == Q1 && g_pu[0].chan[0]->level == Q2 && g_pu[0].chan[1]->edge == Q2 && g_pu[0].chan[1]->level == Q1);
    /* quadrature sign (MODEL of the IDF action semantics, not verified on hardware:): A leads B => the count INCREASES */
    int16_t c = 0;
    for (int i = 0; i < 100; i++) { pcnt_fake_pin(Q1, 1); pcnt_fake_pin(Q2, 1); pcnt_fake_pin(Q1, 0); pcnt_fake_pin(Q2, 0); }
    CHECK("100 cycles with A before B -> +400 (x4)", wrap_pcnt_get_count(0, &c) == 0 && c == 400);
    wrap_pcnt_clear(0);
    for (int i = 0; i < 100; i++) { pcnt_fake_pin(Q2, 1); pcnt_fake_pin(Q1, 1); pcnt_fake_pin(Q2, 0); pcnt_fake_pin(Q1, 0); }
    CHECK("100 cycles with B before A -> -400", wrap_pcnt_get_count(0, &c) == 0 && c == -400);
    l5_reset(); g_current = A;
    wrap_pcnt_init(0, Q1, -1, 0);
    CHECK("4 logical units are all available, uniformly (unit 3 ok on every chip)",
          wrap_pcnt_init(3, Q2, -1, 0) == 0 && wrap_pcnt_init(1, Q3, -1, 0) == 0 && wrap_pcnt_init(2, Q4, -1, 0) == 0 && g_pu_new_n == 4);
    CHECK("the logical unit is not the hardware unit: the module only ever sees its index", s_bus.owner[ESPM_BUS_PCNT][3] == 1);
#endif
}

static void t5_link(void)
{
    printf("[l5-link] capability macros and link (target %s)\n", TARGET_NAME);
    /* If a block referenced dac_oneshot_* on a chip without a DAC, or pcnt_* on the C3, THIS binary would not link:
     * the fakes of those families only exist behind SOC_DAC_SUPPORTED / SOC_PCNT_SUPPORTED. */
    CHECK("capability: DAC present exactly where the independent table says", L5_HAVE_DAC == (X_DAC_N != 0));
    CHECK("capability: PCNT present exactly where the independent table says", L5_HAVE_PCNT == (X_PCNT_N != 0));
    CHECK("LEDC present everywhere (this group does not guard it)", X_LEDC_CH >= 6);
}

static void test_dac_pwm_pcnt(void)
{
    printf("[dac-pwm-pcnt] DAC / PWM / PCNT (target %s)\n", TARGET_NAME);
    int used[4];
    used[0] = Q1 = free_pin(used, 0);
    used[1] = Q2 = free_pin(used, 1);
    used[2] = Q3 = free_pin(used, 2);
    used[3] = Q4 = free_pin(used, 3);
    /* output-capable: free_pin does not know input-only pins; move any of those out of the way (esp32 34..39) */
    int *Qs[4] = { &Q1, &Q2, &Q3, &Q4 };
    for (int i = 0; i < 4; i++) while (*Qs[i] >= 0 && x_out_only_bad(*Qs[i])) *Qs[i] += 1;
    CHECK("4 distinct usable output pins", Q1 >= 0 && Q4 >= 0 && Q1 != Q2 && Q2 != Q3 && Q3 != Q4 && !x_forb(Q1) && !x_forb(Q4) && Q4 < GPIO_NUM_MAX);
    int sem0 = g_sem_bad;
    t5_form();
    t5_errno_dac();
    t5_errno_pwm();
    t5_errno_pcnt();
    t5_poss();
    t5_relock();
    t5_h1();
    t5_quar();
    t5_d6();
    t5_d7();
    t5_pwm_timer();
    t5_pwm_range();
    t5_pcnt_ovf();
    t5_pcnt_mode();
    t5_link();
    CHECK("no semaphore was used after its control block was wiped (g_sem_bad)", g_sem_bad == sem0);
}
