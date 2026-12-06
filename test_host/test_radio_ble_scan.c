/* SPDX-License-Identifier: MIT */
/* CORE-BLOCKS: BLESCAN-CORE */
/*
 * ble_scan: when the stack never reports the end of the scan, the discovery is
 * cancelled, the call reports a timeout and the caller's buffer is left alone;
 * a scan that completes is returned as before.
 *
 * run.sh cuts wrap_ble_scan out of src/espm_syscall.c between BLESCAN-CORE-BEGIN
 * and BLESCAN-CORE-END and compiles it VERBATIM below, against a fake NimBLE
 * discovery and a fake semaphore whose result the test chooses.
 */
#include "radio_fakes.h"
#include "freertos/semphr.h"

#define BLE_MAX_DEVS 32
#define BLE_OWN_ADDR_PUBLIC 0
struct ble_gap_event;
struct ble_gap_disc_params { uint16_t itvl, window; uint8_t passive, filter_duplicates; };

static bool s_ble_ctrl_up = true;   /* the controller-up gate of the real file */
static SemaphoreHandle_t s_ble_scan_sem = NULL;
static espm_ble_device_t s_ble_buf[BLE_MAX_DEVS];
static uint16_t          s_ble_count;

static struct {
    int        disc_rc, devices_to_report;
    int        disc_calls, cancel_calls, take_calls;
    BaseType_t take_rc;
    TickType_t first_ticks;
} b;

static int ble_scan_event_cb(struct ble_gap_event *ev, void *arg) { (void)ev; (void)arg; return 0; }

int ble_gap_disc(uint8_t own, int32_t dur, const struct ble_gap_disc_params *prm,
                 int (*cb)(struct ble_gap_event *, void *), void *arg)
{
    (void)own; (void)dur; (void)prm; (void)cb; (void)arg;
    b.disc_calls++;
    if (b.disc_rc != 0) return b.disc_rc;
    for (int i = 0; i < b.devices_to_report; i++) {
        memset(&s_ble_buf[i], 0, sizeof(s_ble_buf[i]));
        s_ble_buf[i].addr[0] = (uint8_t)(i + 1);
    }
    s_ble_count = (uint16_t)b.devices_to_report;
    return 0;
}

int ble_gap_disc_cancel(void) { b.cancel_calls++; return 0; }

SemaphoreHandle_t xSemaphoreCreateBinary(void) { return (SemaphoreHandle_t)&b; }

BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t t)
{
    (void)s;
    if (b.take_calls++ == 0) b.first_ticks = t;
    return b.take_rc;
}

#include BLESCAN_CORE_INC

int main(void)
{
    espm_ble_device_t out[8];
    uint16_t cnt;
    int rc;

    printf("[ble_scan] a scan whose end the stack never reports is cancelled and reported\n");

    memset(&b, 0, sizeof(b));
    b.take_rc = pdTRUE;
    b.devices_to_report = 2;
    memset(out, 0xEE, sizeof(out));
    cnt = 8;
    rc = wrap_ble_scan(100, out, &cnt);
    CHECK("scan completes: returns 0", rc == 0);
    CHECK("  two devices copied out, discovery not cancelled", cnt == 2 && out[1].addr[0] == 2 && b.cancel_calls == 0);

    memset(&b, 0, sizeof(b));
    b.take_rc = pdFALSE;
    b.devices_to_report = 2;
    memset(out, 0xEE, sizeof(out));
    cnt = 8;
    rc = wrap_ble_scan(100, out, &cnt);
    CHECK("no completion event: returns -ETIMEDOUT", rc == -ETIMEDOUT);
    CHECK("  discovery cancelled once", b.cancel_calls == 1);
    CHECK("  count reported as 0, caller buffer untouched", cnt == 0 && ((unsigned char *)out)[0] == 0xEE);
    CHECK("  the wait was the scan duration plus the 1500 ms margin", b.first_ticks == 100 + 1500);

    memset(&b, 0, sizeof(b));
    b.disc_rc = 5;
    cnt = 8;
    rc = wrap_ble_scan(100, out, &cnt);
    CHECK("discovery refused by the stack: returns -1, nothing waited for", rc == -1 && b.take_calls == 0);

    printf("%d check(s), %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
