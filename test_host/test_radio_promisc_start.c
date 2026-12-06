/* SPDX-License-Identifier: MIT */
/* CORE-BLOCKS: PROMISC-CORE */
/*
 * promisc_start: promiscuous mode is switched on only once the receive
 * callback is installed, and a refusal leaves the ring inactive and no
 * resource bit set.
 *
 * run.sh cuts the promiscuous ring, its callback, wrap_promisc_start and
 * wrap_promisc_stop out of src/espm_syscall.c between PROMISC-CORE-BEGIN and
 * PROMISC-CORE-END and compiles them VERBATIM below, against fake esp_wifi
 * calls that return the code the test asks for.
 */
#include "radio_fakes.h"

typedef enum { WIFI_PKT_MGMT, WIFI_PKT_CTRL, WIFI_PKT_DATA, WIFI_PKT_MISC } wifi_promiscuous_pkt_type_t;
typedef struct {
    struct { unsigned sig_len; } rx_ctrl;
    uint8_t payload[];
} wifi_promiscuous_pkt_t;

static struct {
    esp_err_t cb_rc, prom_rc;
    void (*cb)(void *, wifi_promiscuous_pkt_type_t);
    bool on;
    int  cb_calls, on_calls;
} p;

esp_err_t esp_wifi_set_promiscuous_rx_cb(void (*cb)(void *, wifi_promiscuous_pkt_type_t))
{
    p.cb_calls++;
    if (p.cb_rc != ESP_OK) return p.cb_rc;
    p.cb = cb;
    return ESP_OK;
}

esp_err_t esp_wifi_set_promiscuous(bool en)
{
    if (en) p.on_calls++;
    if (p.prom_rc != ESP_OK) return p.prom_rc;
    p.on = en;
    return ESP_OK;
}

#include PROMISC_CORE_INC

int main(void)
{
    printf("[promisc_start] promiscuous mode needs its receive callback first\n");

    memset(&p, 0, sizeof(p));
    g_res = 0;
    CHECK("callback accepted: promisc_start returns 0", wrap_promisc_start() == 0);
    CHECK("  callback installed, promiscuous on, ring active, bit set",
          p.cb == s_promisc_cb && p.on && s_promisc_ring.active && (g_res & ESPM_RES_PROMISC));
    CHECK("promisc_stop: off, ring inactive, bit cleared",
          wrap_promisc_stop() == 0 && !p.on && !s_promisc_ring.active && !(g_res & ESPM_RES_PROMISC));

    memset(&p, 0, sizeof(p));
    p.cb_rc = ESP_FAIL;
    g_res = 0;
    CHECK("callback refused: promisc_start returns an error", wrap_promisc_start() != 0);
    CHECK("  promiscuous mode was NOT switched on", p.on_calls == 0 && !p.on);
    CHECK("  ring left inactive, no resource bit", !s_promisc_ring.active && !(g_res & ESPM_RES_PROMISC));

    memset(&p, 0, sizeof(p));
    p.prom_rc = ESP_FAIL;
    g_res = 0;
    CHECK("promiscuous mode refused: promisc_start returns an error", wrap_promisc_start() != 0);
    CHECK("  ring left inactive, no resource bit", !s_promisc_ring.active && !(g_res & ESPM_RES_PROMISC));

    printf("%d check(s), %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
