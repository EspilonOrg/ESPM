/* SPDX-License-Identifier: MIT */
/* CORE-BLOCKS: WIFILIFE-CORE */
/*
 * wifi_init_sta / wifi_deinit: bring the radio to "initialised, STA, started"
 * and say so when a step fails.
 *
 * run.sh cuts the two wrappers out of src/espm_syscall.c between
 * WIFILIFE-CORE-BEGIN and WIFILIFE-CORE-END and compiles them VERBATIM below,
 * against a fake esp_wifi driver that keeps the real states (not initialised,
 * initialised, started) and returns the code the test asks for. Nothing here
 * re-implements the logic under test.
 */
#include "radio_fakes.h"

#define ESP_ERR_WIFI_NOT_INIT 0x3001
typedef enum { WIFI_MODE_NULL = 0, WIFI_MODE_STA, WIFI_MODE_AP, WIFI_MODE_APSTA } wifi_mode_t;
typedef struct { int unused; } wifi_init_config_t;
#define WIFI_INIT_CONFIG_DEFAULT() { 0 }

const char *esp_err_to_name(esp_err_t e) { (void)e; return "error"; }

static struct {
    bool        inited, started;
    wifi_mode_t mode;
    esp_err_t   init_rc, set_mode_rc, start_rc;
    int         init_calls, set_mode_calls, start_calls;
} w;

esp_err_t esp_wifi_get_mode(wifi_mode_t *m)
{
    if (!w.inited) return ESP_ERR_WIFI_NOT_INIT;
    *m = w.mode;
    return ESP_OK;
}

esp_err_t esp_wifi_init(const wifi_init_config_t *c)
{
    (void)c;
    w.init_calls++;
    if (w.init_rc != ESP_OK) return w.init_rc;
    w.inited = true;
    w.mode = WIFI_MODE_NULL;
    w.started = false;
    return ESP_OK;
}

esp_err_t esp_wifi_set_mode(wifi_mode_t m)
{
    w.set_mode_calls++;
    if (!w.inited) return ESP_ERR_WIFI_NOT_INIT;
    if (w.set_mode_rc != ESP_OK) return w.set_mode_rc;
    w.mode = m;
    return ESP_OK;
}

esp_err_t esp_wifi_start(void)
{
    w.start_calls++;
    if (!w.inited) return ESP_ERR_WIFI_NOT_INIT;
    if (w.start_rc != ESP_OK) return w.start_rc;
    w.started = true;
    return ESP_OK;
}

esp_err_t esp_wifi_stop(void)   { w.started = false; return ESP_OK; }
esp_err_t esp_wifi_deinit(void) { w.inited = false; w.started = false; return ESP_OK; }

#include WIFILIFE_CORE_INC

static void set_state(bool inited, bool started, wifi_mode_t mode)
{
    memset(&w, 0, sizeof(w));
    w.inited = inited;
    w.started = started;
    w.mode = mode;
}

int main(void)
{
    printf("[wifi_init_sta] the radio is brought up, and a failing step is reported\n");

    set_state(false, false, WIFI_MODE_NULL);
    CHECK("radio not initialised: init_sta returns 0", wrap_wifi_init_sta() == 0);
    CHECK("  esp_wifi_init was called once", w.init_calls == 1);
    CHECK("  the radio ends initialised, in STA mode, started", w.inited && w.mode == WIFI_MODE_STA && w.started);

    set_state(true, false, WIFI_MODE_NULL);
    CHECK("initialised with no mode, not started: returns 0", wrap_wifi_init_sta() == 0);
    CHECK("  STA mode set, radio started, no second init", w.mode == WIFI_MODE_STA && w.started && w.init_calls == 0);

    set_state(true, false, WIFI_MODE_STA);
    CHECK("initialised in STA but stopped: returns 0", wrap_wifi_init_sta() == 0);
    CHECK("  the radio is started", w.started);

    set_state(true, true, WIFI_MODE_STA);
    CHECK("already up: returns 0", wrap_wifi_init_sta() == 0);
    CHECK("  nothing re-initialised, mode untouched, still started",
          w.init_calls == 0 && w.set_mode_calls == 0 && w.mode == WIFI_MODE_STA && w.started);

    set_state(true, true, WIFI_MODE_APSTA);
    CHECK("already up in APSTA: returns 0 and leaves the AP side alone",
          wrap_wifi_init_sta() == 0 && w.mode == WIFI_MODE_APSTA && w.set_mode_calls == 0);

    set_state(false, false, WIFI_MODE_NULL);
    w.init_rc = ESP_FAIL;
    CHECK("esp_wifi_init fails: init_sta reports it", wrap_wifi_init_sta() != 0);
    CHECK("  and starts nothing", w.start_calls == 0 && !w.started);

    set_state(true, false, WIFI_MODE_NULL);
    w.set_mode_rc = ESP_FAIL;
    CHECK("set_mode fails: init_sta reports it and starts nothing", wrap_wifi_init_sta() != 0 && w.start_calls == 0);

    set_state(true, false, WIFI_MODE_STA);
    w.start_rc = ESP_FAIL;
    CHECK("esp_wifi_start fails: init_sta reports it", wrap_wifi_init_sta() != 0);

    set_state(true, true, WIFI_MODE_STA);
    CHECK("deinit: the radio is down", wrap_wifi_deinit() == 0 && !w.inited && !w.started);
    CHECK("deinit then init_sta: returns 0", wrap_wifi_init_sta() == 0);
    CHECK("  the radio is up again, so a scan would find it started",
          w.inited && w.started && w.mode == WIFI_MODE_STA);

    printf("%d check(s), %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
