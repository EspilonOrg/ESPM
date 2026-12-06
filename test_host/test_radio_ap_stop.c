/* SPDX-License-Identifier: MIT */
/* CORE-BLOCKS: APSTOP-CORE */
/*
 * ap_stop: a failed switch back to STA mode is reported, the AP resource bit
 * stays set (the AP is still up) and no "reverted" line is logged.
 *
 * run.sh cuts wrap_ap_stop out of src/espm_syscall.c between APSTOP-CORE-BEGIN
 * and APSTOP-CORE-END and compiles it VERBATIM below, against a fake
 * esp_wifi_set_mode that returns the code the test asks for.
 */
#include "radio_fakes.h"

typedef enum { WIFI_MODE_NULL = 0, WIFI_MODE_STA, WIFI_MODE_AP, WIFI_MODE_APSTA } wifi_mode_t;

static struct { wifi_mode_t mode; esp_err_t set_mode_rc; int set_mode_calls; } w;

esp_err_t esp_wifi_set_mode(wifi_mode_t m)
{
    w.set_mode_calls++;
    if (w.set_mode_rc != ESP_OK) return w.set_mode_rc;
    w.mode = m;
    return ESP_OK;
}

const char *esp_err_to_name(esp_err_t e) { (void)e; return "error"; }

static int g_suppress;
static void msg_suppress_for_mode_switch(void) { g_suppress++; }

#include APSTOP_CORE_INC

int main(void)
{
    printf("[ap_stop] a failed switch back to STA mode is not reported as a success\n");

    memset(&w, 0, sizeof(w));
    w.mode = WIFI_MODE_APSTA;
    g_res = ESPM_RES_AP;
    g_log[0] = 0;
    CHECK("switch succeeds: ap_stop returns 0", wrap_ap_stop() == 0);
    CHECK("  mode is STA, the AP resource bit is cleared", w.mode == WIFI_MODE_STA && !(g_res & ESPM_RES_AP));
    CHECK("  the revert is logged", strstr(g_log, "reverted") != NULL);
    CHECK("  module output was held back for the mode switch", g_suppress == 1);

    memset(&w, 0, sizeof(w));
    w.mode = WIFI_MODE_APSTA;
    w.set_mode_rc = ESP_FAIL;
    g_res = ESPM_RES_AP;
    g_log[0] = 0;
    CHECK("switch fails: ap_stop returns an error", wrap_ap_stop() != 0);
    CHECK("  the AP resource bit stays set, the AP is still up", (g_res & ESPM_RES_AP) != 0);
    CHECK("  no 'reverted' line is logged", strstr(g_log, "reverted") == NULL);

    printf("%d check(s), %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
