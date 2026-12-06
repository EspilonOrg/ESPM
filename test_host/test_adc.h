/* SPDX-License-Identifier: MIT */
/*
 * ADC syscalls. The ADC block of src/espm_syscall.c is EXTRACTED
 * between its ADC-CORE markers by run.sh (not re-implemented) and compiled
 * against a fake oneshot/calibration driver. Ownership runs through the REAL
 * registry and the REAL espm_hwguard.h. The expected channel -> GPIO tables
 * below are written out independently of espm_hwguard.h, so a wrong table
 * turns the test red. Not verified on hardware: a real conversion (known voltage), ADC2
 * vs WiFi on the classic ESP32, eFuse-less silicon.
 */
#define ESPM_ADC_LOCK_MS 200u
#include "adc_stub.h"
#include <unistd.h>

/* ── fake driver ─────────────────────────────────────── */
struct adc_oneshot_unit_ctx_t { int unit; };
struct adc_cali_ctx_t { int serial; };
static int g_a_new_calls, g_a_units_live, g_a_del_unit_calls, g_a_cfg_calls, g_a_read_calls;
static int g_a_cali_made, g_a_cali_live, g_a_cali_deleted, g_a_efuse_calls, g_a_cali_atten, g_a_cali_serial;
static esp_err_t g_a_new_rc, g_a_cfg_rc, g_a_read_rc, g_a_cali_rc, g_a_del_rc, g_a_v_rc;
static int g_a_raw, g_a_mv_override_on, g_a_mv_override, g_a_last_ch, g_a_last_cfg_atten;
static adc_cali_line_fitting_efuse_val_t g_a_efuse;

esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *c, adc_oneshot_unit_handle_t *h)
{
    g_a_new_calls++;
    if (g_a_new_rc != ESP_OK) return g_a_new_rc;
    *h = malloc(sizeof(**h)); (*h)->unit = c->unit_id; g_a_units_live++;
    return ESP_OK;
}
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t h, adc_channel_t ch, const adc_oneshot_chan_cfg_t *c)
{ (void)h; (void)ch; g_a_cfg_calls++; g_a_last_cfg_atten = c->atten; return g_a_cfg_rc; }
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t h, adc_channel_t ch, int *raw)
{ (void)h; g_a_read_calls++; g_a_last_ch = ch; if (g_a_read_rc != ESP_OK) return g_a_read_rc; *raw = g_a_raw; return ESP_OK; }
esp_err_t adc_oneshot_del_unit(adc_oneshot_unit_handle_t h)
{ g_a_del_unit_calls++; free(h); g_a_units_live--; return g_a_del_rc; }

static esp_err_t cali_create(adc_atten_t atten, adc_cali_handle_t *h)
{
    g_a_cali_atten = atten;
    if (g_a_cali_rc != ESP_OK) return g_a_cali_rc;
    *h = malloc(sizeof(**h)); (*h)->serial = ++g_a_cali_made; g_a_cali_serial = (*h)->serial; g_a_cali_live++;
    return ESP_OK;
}
static esp_err_t cali_delete(adc_cali_handle_t h) { free(h); g_a_cali_live--; g_a_cali_deleted++; return ESP_OK; }
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *c, adc_cali_handle_t *h)
{ return cali_create(c->atten, h); }
esp_err_t adc_cali_delete_scheme_curve_fitting(adc_cali_handle_t h) { return cali_delete(h); }
esp_err_t adc_cali_create_scheme_line_fitting(const adc_cali_line_fitting_config_t *c, adc_cali_handle_t *h)
{ return cali_create(c->atten, h); }
esp_err_t adc_cali_delete_scheme_line_fitting(adc_cali_handle_t h) { return cali_delete(h); }
esp_err_t adc_cali_scheme_line_fitting_check_efuse(adc_cali_line_fitting_efuse_val_t *v)
{ g_a_efuse_calls++; *v = g_a_efuse; return ESP_OK; }
/* Each handle scales differently: mv = raw + 1000 * serial, so a read through
 * the wrong channel's handle shows up in the number. */
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t h, int raw, int *mv)
{
    if (g_a_v_rc != ESP_OK) return g_a_v_rc;
    *mv = g_a_mv_override_on ? g_a_mv_override : raw + 1000 * h->serial;
    return ESP_OK;
}

#include ADC_CORE_INC

static void adc_drv_reset(void)
{
    for (int i = 0; i < ESPM_ADC_UNITS; i++) {    /* free what a test left behind */
        for (int c = 0; c < ESPM_ADC_CH_MAX; c++) if (s_adc[i].ch[c].cali) cali_delete(s_adc[i].ch[c].cali);
        if (s_adc[i].h) { free(s_adc[i].h); }
    }
    memset(s_adc, 0, sizeof(s_adc));
    g_a_new_calls = g_a_units_live = g_a_del_unit_calls = g_a_cfg_calls = g_a_read_calls = 0;
    g_a_cali_made = g_a_cali_live = g_a_cali_deleted = g_a_efuse_calls = g_a_cali_atten = g_a_cali_serial = 0;
    g_a_new_rc = g_a_cfg_rc = g_a_read_rc = g_a_cali_rc = g_a_del_rc = g_a_v_rc = ESP_OK;
    g_a_raw = 0; g_a_mv_override_on = 0; g_a_last_ch = -1; g_a_last_cfg_atten = -1;
    g_a_efuse = ADC_CALI_LINE_FITTING_EFUSE_VAL_EFUSE_TP;
    adc_locks_init();
    if (xSemaphoreTake(s_adc_lock, 0)) xSemaphoreGive(s_adc_lock);
}

/* Independent expectation: channels per unit and GPIO of each, per target. */
#if CONFIG_IDF_TARGET_ESP32
static const int X_N[3] = {0, 8, 10};
static const int X_PIN[3][10] = {{0}, {36,37,38,39,32,33,34,35}, {4,0,2,15,13,12,14,27,25,26}};
#elif CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S2
static const int X_N[3] = {0, 10, 10};
static const int X_PIN[3][10] = {{0}, {1,2,3,4,5,6,7,8,9,10}, {11,12,13,14,15,16,17,18,19,20}};
#elif CONFIG_IDF_TARGET_ESP32C3
static const int X_N[3] = {0, 5, 0};
static const int X_PIN[3][10] = {{0}, {0,1,2,3,4}, {0}};
#elif CONFIG_IDF_TARGET_ESP32C6
static const int X_N[3] = {0, 7, 0};
static const int X_PIN[3][10] = {{0}, {0,1,2,3,4,5,6}, {0}};
#endif
static bool x_forbidden(int pin)
{
    for (int k = 0; k < (int)(sizeof(FORBIDDEN) / sizeof(FORBIDDEN[0])); k++)
        if (FORBIDDEN[k] == pin) return true;
    return false;
}

typedef struct { int unit, ch, rc; } rd_t;
static void *rd_thread(void *a) { rd_t *r = a; r->rc = wrap_adc_read_raw(r->unit, r->ch); return NULL; }

static void test_adc(void)
{
    printf("[adc] adc_init / adc_read_raw / adc_read_mv (target %s)\n", TARGET_NAME);

    /* -- (1) exhaustive argument space against the independent table -- */
    int bad = 0, valid = 0;
    for (int u = -1; u <= 3; u++)
        for (int c = -1; c <= 11; c++)
            for (int a = -1; a <= 4; a++) {
                reset_registry(); adc_drv_reset();
                int rc = wrap_adc_init(u, c, a);
                bool ok = (u == 1 || u == 2) && c >= 0 && c < X_N[u < 0 ? 0 : u > 2 ? 0 : u] && a >= 0 && a <= 3;
                int exp_rc = !ok ? -EINVAL : x_forbidden(X_PIN[u][c]) ? -EPERM : 0;
                bool pass = ok && exp_rc == 0 ? (rc == 0 || rc == 1) : rc == exp_rc;
                if (ok && exp_rc == 0) valid++;
                if (!pass) { bad++; printf("    init(%d,%d,%d) = %d, expected %d\n", u, c, a, rc, exp_rc); }
                if (!ok || exp_rc != 0) {
                    if (g_a_new_calls || s_bus.owner[ESPM_BUS_ADC][0] || s_bus.owner[ESPM_BUS_ADC][1] ||
                        s_entries[0].resources & ESPM_RES_ADC) {
                        bad++; printf("    rejected init(%d,%d,%d) touched the driver or claimed\n", u, c, a);
                    }
                }
            }
    CHECK("every (unit,channel,atten) in -1..3/-1..11/-1..4 gets the expected code", bad == 0);
    CHECK("valid pairs x 4 attens reached (non-vacuous)", valid == 4 * (X_N[1] + X_N[2]));
    /* channel -> GPIO map against the independent table, every valid pair */
    int map_bad = 0;
    for (int u = 1; u <= 2; u++)
        for (int c = 0; c < X_N[u]; c++)
            if (espm_adc_pin(u, c) != X_PIN[u][c]) map_bad++;
    CHECK("channel -> GPIO map identical to the independent table", map_bad == 0);
    CHECK("pair one past the last channel has no pin", espm_adc_pin(1, X_N[1]) == -1 && espm_adc_pin(2, X_N[2]) == -1);

    /* -- (2) claim, resource bit, return values -- */
    reset_registry(); adc_drv_reset();
    CHECK("init(1,0,3) calibrated -> 0", wrap_adc_init(1, 0, 3) == 0);
    CHECK("unit claimed as (ADC, unit-1) by modA", s_bus.owner[ESPM_BUS_ADC][0] == 1);
    CHECK("module holds ESPM_RES_ADC", (s_entries[0].resources & ESPM_RES_ADC) != 0);
    CHECK("driver: 1 unit, 1 channel config, 1 calibration",
          g_a_new_calls == 1 && g_a_cfg_calls == 1 && g_a_cali_live == 1);
    CHECK("atten passed to the driver as given", g_a_last_cfg_atten == 3 && g_a_cali_atten == 3);
    CHECK("second channel, same unit, same module: ok, no second unit handle",
          wrap_adc_init(1, 1, 0) == 0 && g_a_new_calls == 1 && g_a_cali_live == 2);

    /* -- (3) another module: unit is the granularity -- */
    g_current = B;
    int before_new = g_a_new_calls, before_cfg = g_a_cfg_calls;
    CHECK("modB init on a unit modA holds (other channel) -> -EBUSY",
          wrap_adc_init(1, 2, 0) == -EBUSY);
    CHECK("... driver untouched, modA still owns the unit, modB got no resource bit",
          g_a_new_calls == before_new && g_a_cfg_calls == before_cfg &&
          s_bus.owner[ESPM_BUS_ADC][0] == 1 && !(s_entries[1].resources & ESPM_RES_ADC));
    CHECK("modB read_raw on modA's unit -> -EPERM, driver not read", wrap_adc_read_raw(1, 0) == -EPERM && g_a_read_calls == 0);
    CHECK("modB read_mv on modA's unit -> -EPERM, driver not read", wrap_adc_read_mv(1, 0) == -EPERM && g_a_read_calls == 0);
    if (X_N[2] > 0) {
        CHECK("modB takes the OTHER unit", wrap_adc_init(2, 0, 0) == 0 && s_bus.owner[ESPM_BUS_ADC][1] == 2);
    }
    g_current = A;

    /* -- (4) read_raw -- */
    g_a_raw = 0;    CHECK("raw 0 passes through", wrap_adc_read_raw(1, 0) == 0);
    g_a_raw = 1234; CHECK("raw 1234 passes through, on the asked channel", wrap_adc_read_raw(1, 1) == 1234 && g_a_last_ch == 1);
    g_a_raw = 4095; CHECK("raw 4095 is returned as 4095 (only mv refuses saturation)", wrap_adc_read_raw(1, 0) == 4095);
    g_a_raw = 4096; CHECK("a code above 12 bits -> -EIO, never passed on", wrap_adc_read_raw(1, 0) == -EIO);
    g_a_raw = -3;   CHECK("a negative code -> -EIO (it would read as an errno)", wrap_adc_read_raw(1, 0) == -EIO);
    g_a_raw = 10;
    g_a_read_rc = ESP_ERR_TIMEOUT; CHECK("driver TIMEOUT (ADC2 held by WiFi) -> -EAGAIN", wrap_adc_read_raw(1, 0) == -EAGAIN);
    g_a_read_rc = ESP_FAIL;        CHECK("other driver failure -> -EIO", wrap_adc_read_raw(1, 0) == -EIO);
    g_a_read_rc = ESP_OK;
    CHECK("channel never configured on a held unit -> -ENODEV", wrap_adc_read_raw(1, 2) == -ENODEV);
    CHECK("read on a pair out of range -> -EINVAL",
          wrap_adc_read_raw(0, 0) == -EINVAL && wrap_adc_read_raw(3, 0) == -EINVAL &&
          wrap_adc_read_raw(1, -1) == -EINVAL && wrap_adc_read_raw(1, X_N[1]) == -EINVAL);

    /* -- (5) read_mv: the voltage guard -- */
    g_a_raw = 100;
    CHECK("mv of channel 0 goes through channel 0's calibration (serial 1)", wrap_adc_read_mv(1, 0) == 1100);
    CHECK("mv of channel 1 goes through channel 1's calibration (serial 2)", wrap_adc_read_mv(1, 1) == 2100);
    g_a_raw = 4095;
    CHECK("saturated reading -> -ERANGE, not a millivolt value", wrap_adc_read_mv(1, 0) == -ERANGE);
    g_a_raw = 4094; CHECK("one code below full scale still converts", wrap_adc_read_mv(1, 0) == 4094 + 1000);
    g_a_raw = 100; g_a_mv_override_on = 1; g_a_mv_override = -40;
    CHECK("calibration fit below zero is clamped to 0", wrap_adc_read_mv(1, 0) == 0);
    g_a_mv_override_on = 0;
    g_a_v_rc = ESP_FAIL; CHECK("conversion failure -> -EIO", wrap_adc_read_mv(1, 0) == -EIO);
    g_a_v_rc = ESP_OK;
    g_a_read_rc = ESP_ERR_TIMEOUT; CHECK("mv: driver TIMEOUT -> -EAGAIN", wrap_adc_read_mv(1, 0) == -EAGAIN);
    g_a_read_rc = ESP_OK;
    CHECK("mv on a channel never configured -> -ENODEV", wrap_adc_read_mv(1, 2) == -ENODEV);

    /* -- (6) no calibration: init returns 1, mv refuses, raw still works -- */
    reset_registry(); adc_drv_reset();
#if CONFIG_IDF_TARGET_ESP32
    g_a_efuse = ADC_CALI_LINE_FITTING_EFUSE_VAL_DEFAULT_VREF;   /* no eFuse value burnt */
    CHECK("classic ESP32, default-Vref only -> init returns 1", wrap_adc_init(1, 0, 0) == 1);
    CHECK("... the scheme is NOT built on the default Vref (no 1100 mV guess)", g_a_cali_made == 0 && g_a_efuse_calls == 1);
    g_a_efuse = ADC_CALI_LINE_FITTING_EFUSE_VAL_EFUSE_VREF;
    reset_registry(); adc_drv_reset();
    CHECK("classic ESP32, eFuse Vref burnt -> init returns 0", wrap_adc_init(1, 0, 0) == 0 && g_a_cali_made == 1);
    reset_registry(); adc_drv_reset();
    g_a_efuse = ADC_CALI_LINE_FITTING_EFUSE_VAL_DEFAULT_VREF;
    wrap_adc_init(1, 0, 0);
#else
    g_a_cali_rc = ESP_ERR_NOT_SUPPORTED;                          /* eFuse bits not burnt */
    CHECK("eFuse without calibration -> init returns 1", wrap_adc_init(1, 0, 0) == 1);
#endif
    CHECK("uncalibrated init is a success: claim and resource bit kept",
          s_bus.owner[ESPM_BUS_ADC][0] == 1 && (s_entries[0].resources & ESPM_RES_ADC) && g_a_units_live == 1);
    g_a_raw = 2000;
    CHECK("read_mv without calibration -> -ENOTSUP, driver not read", wrap_adc_read_mv(1, 0) == -ENOTSUP && g_a_read_calls == 0);
    CHECK("read_raw still works", wrap_adc_read_raw(1, 0) == 2000);

    /* -- (7) re-init of a channel changes atten and replaces its calibration -- */
    reset_registry(); adc_drv_reset();
    wrap_adc_init(1, 0, 0);
    CHECK("re-init same channel, new atten: ok", wrap_adc_init(1, 0, 2) == 0);
    CHECK("old calibration deleted, new one built with the new atten, one live",
          g_a_cali_deleted == 1 && g_a_cali_live == 1 && g_a_cali_atten == 2 && g_a_new_calls == 1);
    g_a_raw = 7;
    CHECK("reads use the NEW calibration (serial 2)", wrap_adc_read_mv(1, 0) == 1007 + 1000);

    /* -- (8) driver failures: translated, nothing left installed, claim returned -- */
    reset_registry(); adc_drv_reset();
    g_a_new_rc = ESP_ERR_INVALID_STATE;
    CHECK("new_unit INVALID_STATE (unit used elsewhere) -> -EBUSY, claim returned",
          wrap_adc_init(1, 0, 0) == -EBUSY && s_bus.owner[ESPM_BUS_ADC][0] == 0 && !(s_entries[0].resources & ESPM_RES_ADC));
    g_a_new_rc = ESP_ERR_INVALID_ARG;
    CHECK("new_unit INVALID_ARG -> -EINVAL", wrap_adc_init(1, 0, 0) == -EINVAL && s_bus.owner[ESPM_BUS_ADC][0] == 0);
    g_a_new_rc = ESP_ERR_NO_MEM;
    CHECK("new_unit NO_MEM -> -ENOMEM", wrap_adc_init(1, 0, 0) == -ENOMEM && s_bus.owner[ESPM_BUS_ADC][0] == 0);
    g_a_new_rc = ESP_FAIL;
    CHECK("new_unit other -> -EIO", wrap_adc_init(1, 0, 0) == -EIO && s_bus.owner[ESPM_BUS_ADC][0] == 0);
    g_a_new_rc = ESP_OK; g_a_cfg_rc = ESP_ERR_INVALID_ARG;
    CHECK("config_channel INVALID_ARG -> -EINVAL", wrap_adc_init(1, 0, 0) == -EINVAL);
    CHECK("... the unit handle this call created is deleted again, claim returned",
          g_a_units_live == 0 && s_adc[0].h == NULL && s_bus.owner[ESPM_BUS_ADC][0] == 0 && g_a_cali_made == 0);
    g_a_cfg_rc = ESP_FAIL;
    CHECK("config_channel other -> -EIO", wrap_adc_init(1, 0, 0) == -EIO && g_a_units_live == 0);
    g_a_cfg_rc = ESP_OK;
    CHECK("the same call succeeds once the driver does (nothing stuck)", wrap_adc_init(1, 0, 0) >= 0);
    g_a_cfg_rc = ESP_FAIL;
    CHECK("config failure on a unit the module already holds keeps that unit",
          wrap_adc_init(1, 1, 0) == -EIO && g_a_units_live == 1 && s_bus.owner[ESPM_BUS_ADC][0] == 1);
    g_a_cfg_rc = ESP_OK;

    /* -- (9) unload, hand-over, teardown -- */
    reset_registry(); adc_drv_reset();
    wrap_adc_init(1, 0, 0); wrap_adc_init(1, 1, 0);
    espm_bus_dirty_owner(&s_bus, 1);                              /* clean unload of modA */
    CHECK("unload: unit DIRTY, driver still installed (no blocking removal)",
          s_bus.owner[ESPM_BUS_ADC][0] == ESPM_BUS_DIRTY && g_a_units_live == 1 && g_a_del_unit_calls == 0);
    CHECK("the dead module's read is refused (-EPERM)", wrap_adc_read_raw(1, 0) == -EPERM);
    g_current = B;
    g_a_raw = 50;
    CHECK("modB claims the DIRTY unit: init ok", wrap_adc_init(1, 3, 1) >= 0);
    CHECK("... the previous driver state was removed first (unit + 2 calibrations), then a fresh one built",
          g_a_del_unit_calls == 1 && g_a_cali_deleted == 2 && g_a_new_calls == 2 && g_a_units_live == 1);
    CHECK("... modB owns the unit; modA's channels are gone (-ENODEV for modB)",
          s_bus.owner[ESPM_BUS_ADC][0] == 2 && wrap_adc_read_raw(1, 0) == -ENODEV);
    g_current = A;
    CHECK("modA, no longer owner, -EPERM", wrap_adc_read_raw(1, 3) == -EPERM);
    adc_drv_reset();
    CHECK("teardown of a unit never brought up: 0, driver untouched",
          adc_bus_teardown(0) == 0 && adc_bus_teardown(1) == 0 && g_a_del_unit_calls == 0);
    CHECK("teardown index out of range: 0", adc_bus_teardown(-1) == 0 && adc_bus_teardown(2) == 0);
    reset_registry(); adc_drv_reset();
    wrap_adc_init(1, 0, 0);
    g_a_del_rc = ESP_FAIL;
    CHECK("driver refuses to delete the unit -> teardown -1 (registry quarantines)", adc_bus_teardown(0) == -1);
    g_a_del_rc = ESP_OK;
    CHECK("... and the local state is cleared either way", s_adc[0].h == NULL && !s_adc[0].ch[0].cfg);
    adc_drv_reset();   /* ADC_CORE's del_unit freed the handle: nothing double-freed */

    /* -- (10) lock: bounded wait, possession re-checked after it -- */
    reset_registry(); adc_drv_reset();
    wrap_adc_init(1, 0, 0);
    g_a_raw = 5;
    CHECK("lock taken by the test", xSemaphoreTake(s_adc_lock, 0));
    rd_t r0 = {1, 0, 99};
    pthread_t th;
    pthread_create(&th, NULL, rd_thread, &r0);
    pthread_join(th, NULL);
    xSemaphoreGive(s_adc_lock);
    CHECK("read while the lock is held elsewhere gives up: -EAGAIN, driver not read",
          r0.rc == -EAGAIN && g_a_read_calls == 0);
    CHECK("lock taken again", xSemaphoreTake(s_adc_lock, 0));
    rd_t r1 = {1, 0, 99};
    pthread_create(&th, NULL, rd_thread, &r1);
    usleep(40000);
    espm_registry_bus_release(ESPM_BUS_ADC, 0);          /* the module loses the unit meanwhile */
    xSemaphoreGive(s_adc_lock);
    pthread_join(th, NULL);
    CHECK("waiter re-checked possession after the lock: -EPERM, driver not read",
          r1.rc == -EPERM && g_a_read_calls == 0);
}
