/* SPDX-License-Identifier: MIT */
/* CORE-BLOCKS: MODEMAT-CORE */
/* SANITIZE: address */
/*
 * modem_at and modem_signal: the modem driver never gets a buffer a module owns.
 *
 * esp_modem_at() has no length parameter. It writes its answer, cut to
 * CONFIG_ESP_MODEM_C_API_STR_MAX bytes with the NUL included, into the buffer it is given. The fake
 * below does the same with an answer the test chooses. A module that asked for 32 bytes used to
 * receive up to 128 of them, and the answer is not the module's to choose: an SMS text, an operator
 * name.
 *
 * run.sh cuts wrap_modem_at and wrap_modem_signal out of src/espm_syscall.c between MODEMAT-CORE-BEGIN
 * and MODEMAT-CORE-END and compiles them VERBATIM below. It builds this test with AddressSanitizer
 * (the SANITIZE line above): the buffers the module side owns are heap blocks of EXACTLY the size
 * passed as resp_len, so one byte past it is a heap-buffer-overflow and the run stops.
 *
 * Usage: t_test_radio_modem_at [canary | heap | signal]   (no argument: the three, in that order)
 *   canary  the overrun seen without the sanitizer: bytes planted after the buffer must stay untouched
 *   heap    heap blocks of exactly resp_len bytes, for resp_len from 1 to 200
 *   signal  modem_signal with an operator name longer than the 64 bytes it used to give the driver
 */
#include "radio_fakes.h"
#include <stdlib.h>

typedef struct esp_modem_dce_t esp_modem_dce_t;

static int s_dce_object;
static int s_have_dce = 1;
esp_modem_dce_t *gprs_dce_get(void) { return s_have_dce ? (esp_modem_dce_t *)&s_dce_object : NULL; }

static char s_answer_any[512], s_answer_csq[512], s_answer_cops[512];
static int  s_rc, s_calls, s_last_timeout;

int esp_modem_at(esp_modem_dce_t *dce, const char *cmd, char *out, int timeout)
{
    (void)dce;
    s_calls++;
    s_last_timeout = timeout;
    const char *a = strstr(cmd, "CSQ") ? s_answer_csq : strstr(cmd, "COPS") ? s_answer_cops : s_answer_any;
    if (out) {   /* the real driver: the answer, cut to the C API size, copied with a NUL */
        size_t n = strlen(a);
        if (n > CONFIG_ESP_MODEM_C_API_STR_MAX - 1) n = CONFIG_ESP_MODEM_C_API_STR_MAX - 1;
        memcpy(out, a, n);
        out[n] = '\0';
    }
    return s_rc;
}

#include MODEMAT_CORE_INC

static void longstr(char *dst, char c, size_t n) { memset(dst, c, n); dst[n] = '\0'; }

static void test_canary(void)
{
    printf("[canary] the answer never reaches past resp_len (bytes planted after the buffer)\n");
    s_rc = 0; s_have_dce = 1; s_calls = 0;

    struct { char buf[32]; unsigned char canary[160]; } s;
    longstr(s_answer_any, 'A', 127);
    memset(&s, 0xA5, sizeof(s));
    int rc = wrap_modem_at("AT+CMGR=1", s.buf, sizeof(s.buf), 5000);
    int clean = 1;
    for (size_t i = 0; i < sizeof(s.canary); i++) if (s.canary[i] != 0xA5) clean = 0;
    CHECK("127-byte answer into 32 bytes: returns 0 (a cut answer is not an error)", rc == 0);
    CHECK("  the 160 bytes after the buffer are untouched", clean);
    CHECK("  the buffer holds the first 31 bytes and a NUL",
          s.buf[0] == 'A' && s.buf[30] == 'A' && s.buf[31] == '\0');
    CHECK("  the timeout reaches the driver unchanged", s_last_timeout == 5000);

    char b[64];
    memset(b, 0x55, sizeof(b));
    snprintf(s_answer_any, sizeof(s_answer_any), "Revision: 1418B04SIM800L24");
    rc = wrap_modem_at("AT+CGMR", b, sizeof(b), 3000);
    int zero_tail = 1;
    for (size_t i = strlen("Revision: 1418B04SIM800L24") + 1; i < sizeof(b); i++) if (b[i] != 0) zero_tail = 0;
    CHECK("short answer: copied whole, returns 0", rc == 0 && !strcmp(b, "Revision: 1418B04SIM800L24"));
    CHECK("  the rest of the buffer is zero, as it always was", zero_tail);

    s_rc = ESP_FAIL;
    snprintf(s_answer_any, sizeof(s_answer_any), "+CME ERROR: 10");
    memset(b, 0x55, sizeof(b));
    rc = wrap_modem_at("AT+CPIN?", b, sizeof(b), 1000);
    CHECK("modem error: returns -1 and the error text still reaches the module", rc == -1 && !strcmp(b, "+CME ERROR: 10"));
    s_rc = 0;

    int before = s_calls;
    memset(b, 0x55, sizeof(b));
    CHECK("resp == NULL is refused", wrap_modem_at("AT", NULL, 16, 1000) == -1);
    CHECK("resp_len == 0 is refused and the buffer is not touched",
          wrap_modem_at("AT", b, 0, 1000) == -1 && (unsigned char)b[0] == 0x55 && (unsigned char)b[63] == 0x55);
    CHECK("cmd == NULL is refused", wrap_modem_at(NULL, b, sizeof(b), 1000) == -1);
    s_have_dce = 0;
    CHECK("no modem object: returns -1", wrap_modem_at("AT", b, sizeof(b), 1000) == -1);
    s_have_dce = 1;
    CHECK("  none of the refusals reached the driver", s_calls == before);
}

static void test_heap(void)
{
    printf("[heap] heap blocks of exactly resp_len bytes (AddressSanitizer stops a write past them)\n");
    s_rc = 0; s_have_dce = 1;
    longstr(s_answer_any, 'B', 127);
    static const size_t sizes[] = { 1, 2, 31, 32, 64, 127, 128, 129, 200 };
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        size_t cap = sizes[i];
        char *p = malloc(cap);
        memset(p, 0x77, cap);
        int rc = wrap_modem_at("AT+CMGR=1", p, cap, 5000);
        size_t want = cap - 1 < 127 ? cap - 1 : 127;
        int ended = memchr(p, 0, cap) != NULL;
        char name[96];
        snprintf(name, sizeof(name), "resp_len %zu: returns 0, %zu byte(s) and a NUL inside the block", cap, want);
        CHECK(name, rc == 0 && ended && strlen(p) == want);
        free(p);
    }
}

static void test_signal(void)
{
    printf("[signal] modem_signal with an operator name longer than the old 64-byte buffer\n");
    s_rc = 0; s_have_dce = 1;
    snprintf(s_answer_csq, sizeof(s_answer_csq), "+CSQ: 20,0");
    char name[101];
    longstr(name, 'N', 100);
    snprintf(s_answer_cops, sizeof(s_answer_cops), "+COPS: 0,0,\"%s\",7", name);   /* 116 characters */
    int rssi = 0;
    char *oper = malloc(32);
    int rc = wrap_modem_signal(&rssi, oper);
    CHECK("returns 0", rc == 0);
    CHECK("  CSQ 20 gives -113 + 2 * 20 = -73 dBm", rssi == -73);
    CHECK("  the operator name is cut to 31 characters and ended inside the 32-byte block",
          memchr(oper, 0, 32) != NULL && strlen(oper) == 31 && oper[0] == 'N' && oper[30] == 'N');
    free(oper);
}

int main(int argc, char **argv)
{
    const char *only = argc > 1 ? argv[1] : NULL;
    if (!only || !strcmp(only, "canary")) test_canary();
    if (!only || !strcmp(only, "heap"))   test_heap();
    if (!only || !strcmp(only, "signal")) test_signal();
    printf("%d check(s), %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
