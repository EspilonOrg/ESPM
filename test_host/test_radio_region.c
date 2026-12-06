/* SPDX-License-Identifier: MIT */
/* CORE-BLOCKS: MODEMAT-CORE SMS-CORE */
/* SANITIZE: address */
/*
 * The modem syscalls and the region.
 *
 * A task deleted inside the modem driver leaves its command lock taken for good, and every later modem command, the firmware's own GPRS
 * reconnection included, waits for it. modem_at, modem_signal and modem_sms_send therefore run their foreign calls inside a REGION of the
 * registry (espm_registry_priv.h): nothing deletes the task while it is in one. This test cuts the three wrappers out of src/espm_syscall.c
 * (run.sh does it, MODEMAT-CORE and SMS-CORE) and compiles them VERBATIM against a fake driver and a counting fake of the two region calls
 * (radio_fakes.h). What it proves:
 *   1. the driver is called INSIDE a region (the fake reads the depth at the moment it is called), once per call for modem_at, once for the two
 *      queries of modem_signal, once for both exchanges of modem_sms_send;
 *   2. the region is closed at every return, the failures of the driver included;
 *   3. a call that is refused before the driver (a bad argument, no modem, a timeout above the ceiling) opens no region and sends nothing;
 *   4. a module that is being stopped (the region cannot be entered) gets -1 and the driver is not called;
 *   5. modem_at refuses a timeout above ESPM_MODEM_TIMEOUT_MAX_MS (120000) and accepts the ceiling itself: every region has a bound, and
 *      a timeout the module chooses must not outrun it.
 * What it does not prove: that the registry keeps the killers out of a region (tasks/cases_region.inc does, in the model of the scheduler),
 * nor anything about the real driver or a real modem.
 */
#include <stdlib.h>
#include "radio_fakes.h"
#include "espm_module.h"        /* ESPM_MODEM_TIMEOUT_MAX_MS */

typedef struct esp_modem_dce_t esp_modem_dce_t;

static int s_dce_object;
static int s_have_dce = 1;
esp_modem_dce_t *gprs_dce_get(void) { return s_have_dce ? (esp_modem_dce_t *)&s_dce_object : NULL; }

static int s_calls, s_calls_outside, s_last_timeout, s_at_rc, s_sms_rc;

/* A call reaches the driver: counted, and counted again if no region is open at that moment. */
static void note_call(void)
{
    s_calls++;
    if (g_region_open != 1) s_calls_outside++;
}

int esp_modem_at(esp_modem_dce_t *dce, const char *cmd, char *out, int timeout)
{
    (void)dce; (void)cmd;
    note_call();
    s_last_timeout = timeout;
    if (out) out[0] = '\0';
    return s_at_rc;
}

int esp_modem_send_sms(esp_modem_dce_t *dce, const char *number, const char *message)
{
    (void)dce; (void)number; (void)message;
    note_call();
    return s_sms_rc;
}

#include MODEMAT_CORE_INC
#include SMS_CORE_INC

static void reset(void)
{
    s_calls = s_calls_outside = s_last_timeout = 0;
    s_at_rc = s_sms_rc = ESP_OK;
    s_have_dce = 1;
    g_region_open = g_region_enters = g_region_leaves = 0;
    g_region_refused = false;
}

static int closed_once(void) { return g_region_enters == 1 && g_region_leaves == 1 && g_region_open == 0; }

static void test_at(void)
{
    char b[64];
    printf("[modem_at] the call is a region, with a ceiling\n");

    reset();
    CHECK("returns 0", wrap_modem_at("AT", b, sizeof(b), 5000) == 0);
    CHECK("  one region, opened and closed", closed_once());
    CHECK("  the driver was called inside it", s_calls == 1 && s_calls_outside == 0);

    reset(); s_at_rc = ESP_FAIL;
    CHECK("a failure of the driver returns -1 and the region is closed", wrap_modem_at("AT", b, sizeof(b), 5000) == -1 && closed_once());

    reset();
    CHECK("resp == NULL is refused: no region, nothing sent", wrap_modem_at("AT", NULL, 16, 1000) == -1 && g_region_enters == 0 && s_calls == 0);
    s_have_dce = 0;
    CHECK("no modem object is refused: no region, nothing sent", wrap_modem_at("AT", b, sizeof(b), 1000) == -1 && g_region_enters == 0 && s_calls == 0);

    reset(); g_region_refused = true;
    CHECK("a module that is being stopped is refused and the driver is not called", wrap_modem_at("AT", b, sizeof(b), 1000) == -1 && s_calls == 0);

    reset();
    CHECK("the ceiling itself is accepted and reaches the driver unchanged",
          wrap_modem_at("AT", b, sizeof(b), ESPM_MODEM_TIMEOUT_MAX_MS) == 0 && s_last_timeout == ESPM_MODEM_TIMEOUT_MAX_MS);
    reset();
    CHECK("one millisecond above the ceiling is refused: nothing sent, no region",
          wrap_modem_at("AT", b, sizeof(b), ESPM_MODEM_TIMEOUT_MAX_MS + 1) == -1 && s_calls == 0 && g_region_enters == 0);
    CHECK("0xFFFFFFFF is refused the same way (a timeout is not cut, it is refused)",
          wrap_modem_at("AT", b, sizeof(b), 0xFFFFFFFFu) == -1 && s_calls == 0 && g_region_enters == 0);
}

static void test_signal(void)
{
    int rssi = 0;
    char oper[32];
    printf("[modem_signal] the two queries are one region\n");

    reset();
    CHECK("returns 0", wrap_modem_signal(&rssi, oper) == 0);
    CHECK("  one region for both queries, opened and closed", closed_once());
    CHECK("  both queries reached the driver inside it", s_calls == 2 && s_calls_outside == 0);

    reset(); g_region_refused = true;
    CHECK("a module that is being stopped gets -1 and the driver is not called", wrap_modem_signal(&rssi, oper) == -1 && s_calls == 0);
}

static void test_sms(void)
{
    printf("[modem_sms_send] the text mode and the send are one region\n");

    reset();
    CHECK("returns 0", wrap_modem_sms_send("+33612345678", "hello") == 0);
    CHECK("  one region for both exchanges, opened and closed", closed_once());
    CHECK("  both exchanges reached the driver inside it", s_calls == 2 && s_calls_outside == 0);

    reset(); s_at_rc = ESP_FAIL;
    CHECK("the modem refuses text mode: -1, nothing else is sent, the region is closed",
          wrap_modem_sms_send("+33612345678", "hello") == -1 && s_calls == 1 && closed_once());

    reset(); s_sms_rc = ESP_ERR_TIMEOUT;
    CHECK("the send fails: -1 and the region is closed", wrap_modem_sms_send("+33612345678", "hello") == -1 && s_calls == 2 && closed_once());

    reset();
    CHECK("a destination that is not a number is refused before any region",
          wrap_modem_sms_send("12;34", "hello") == -1 && g_region_enters == 0 && s_calls == 0);

    reset(); g_region_refused = true;
    CHECK("a module that is being stopped gets -1 and the driver is not called",
          wrap_modem_sms_send("+33612345678", "hello") == -1 && s_calls == 0);
}

int main(void)
{
    test_at();
    test_signal();
    test_sms();
    printf("%d check(s), %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
