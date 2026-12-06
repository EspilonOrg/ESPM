/* SPDX-License-Identifier: MIT */
/* CORE-BLOCKS: SMS-CORE */
/* SANITIZE: address */
/*
 * modem_sms_send, what it owes its caller:
 *
 *  1. When the modem refuses text mode (AT+CMGF=1) nothing else is sent. The text and its Ctrl-Z must never
 *     reach the modem as a command line.
 *  2. What is sent is sent WHOLE. A text of up to 160 bytes goes out with its Ctrl-Z, and a destination of up to
 *     20 characters keeps its closing quote. A text or a destination that does not fit is refused with -1 BEFORE
 *     the modem hears anything, not even AT+CMGF=1: cut short, a line is a message that never ends.
 *  3. The strings of the module are read for at most one byte past the limit, so a string that lost its NUL
 *     cannot make the wrapper read on.
 *  4. A text holding Ctrl-Z or ESC is refused with -1 before the modem hears anything: the modem reads those bytes as
 *     protocol, not as content. So is a destination that is not a number: an optional '+' first, then digits (at least one),
 *     and nothing else (a list of bytes to refuse had missed the backspace, which the modem reads as "erase the character
 *     before it").
 *  5. The text goes out only after the '>' prompt of AT+CMGS, and the one that decides is the driver: the send goes through
 *     esp_modem_send_sms(), which sends AT+CMGS, waits for a '>' and sends nothing more without one. A silent modem, a refusal
 *     and a bare OK all stop at the destination line, with -1: the modem is in command mode, and a text that starts with AT
 *     would be executed.
 *     WHAT THE FAKE PROVES, AND WHAT IT DOES NOT. The fake esp_modem_send_sms below is written from the source of esp_modem 1.4.2
 *     (src/esp_modem_command_library.cpp, send_sms), and the code under test relies on the same reading. So this test shows that
 *     ESPM hands the send to the driver and never puts the text on the wire itself - the version before took the timeout of
 *     esp_modem_at() for the prompt, and a modem that said nothing gives the same timeout. It does NOT show that the real driver
 *     behaves as the fake does: that is the word of the source, read, and not a measurement. Nor does it show what a real modem sends.
 *
 * run.sh cuts wrap_modem_sms_send out of src/espm_syscall.c between SMS-CORE-BEGIN and SMS-CORE-END and compiles
 * it VERBATIM below, against a fake esp_modem_at that records every line and returns the code the test chooses
 * per call. The fake also writes an answer into the buffer it is given, as the driver does, and the test runs
 * under AddressSanitizer: the response buffer must hold what the driver writes, the command buffer must hold the
 * longest line, and every string the test hands over is a heap block of exactly its size.
 *
 * Each send also logs what the modem received (how many lines, the length and last byte of the last one, whether
 * the destination kept its closing quote), whether the check passes or not: a run against code that cuts the line
 * shows it cut, without its Ctrl-Z.
 */
#include <stdlib.h>
#include "radio_fakes.h"

typedef struct esp_modem_dce_t esp_modem_dce_t;

static int s_dce_object;
esp_modem_dce_t *gprs_dce_get(void) { return (esp_modem_dce_t *)&s_dce_object; }

#define LINE_SIZE 256   /* the longest line a correct call sends is 161 characters */
/* The modem, as the test sees it: the lines it RECEIVES, in order (m.line, m.n), and what it answers to each. Left alone it answers
 * as a working one does: OK to everything but AT+CMGS, which it answers with the '>' prompt. modem_says(i, ...) overrides the answer
 * to the i-th line. Two entry points of the driver sit on it, and turn the modem's answer into a return code the way esp-modem does:
 *   - esp_modem_at() (generic_get_string): OK -> ESP_OK, ERROR -> ESP_FAIL, anything else - the prompt, which has no end of line, or
 *     no answer at all - -> ESP_ERR_TIMEOUT. The prompt and silence are the SAME code here, as they are in the driver;
 *   - esp_modem_send_sms() (send_sms, esp_modem 1.4.2): sends AT+CMGS="number", looks for a '>' in the answer and, without one, returns
 *     ESP_ERR_TIMEOUT having sent nothing else - silence, ERROR and a bare OK alike; with one, sends the text and its Ctrl-Z and
 *     returns the verdict of THAT line.
 * The second is written from the source (src/esp_modem_command_library.cpp, send_sms): it is the contract the code under test relies
 * on, not something this file measures. */
enum { SAYS_DEFAULT, SAYS_OK, SAYS_ERROR, SAYS_PROMPT, SAYS_SILENT };
static struct { char line[4][LINE_SIZE]; int n; int says[4]; int at_calls; int sms_calls; int sms_rc; char answer[256]; } m;
static void modem_says(int line, int what) { m.says[line] = what; }

/* A line reaches the modem; what it answers. */
static int modem_receives(const char *line)
{
    int i = m.n++;
    if (i >= 4) return SAYS_SILENT;
    strncpy(m.line[i], line, sizeof(m.line[i]) - 1);
    if (m.says[i] != SAYS_DEFAULT) return m.says[i];
    return strncmp(line, "AT+CMGS=", 8) == 0 ? SAYS_PROMPT : SAYS_OK;
}

int esp_modem_at(esp_modem_dce_t *dce, const char *cmd, char *out, int timeout)
{
    (void)dce; (void)timeout;
    if (out) {   /* the real driver writes its answer, cut to the C API size, into the buffer it is given */
        size_t len = strlen(m.answer);
        if (len > CONFIG_ESP_MODEM_C_API_STR_MAX - 1) len = CONFIG_ESP_MODEM_C_API_STR_MAX - 1;
        memcpy(out, m.answer, len);
        out[len] = '\0';
    }
    m.at_calls++;
    switch (modem_receives(cmd)) {
    case SAYS_OK:    return ESP_OK;
    case SAYS_ERROR: return ESP_FAIL;
    default:         return ESP_ERR_TIMEOUT;   /* the prompt has no end of line and silence has no answer: the same timeout */
    }
}

/* The send of esp_modem 1.4.2, over the same modem. */
int esp_modem_send_sms(esp_modem_dce_t *dce, const char *number, const char *message)
{
    char line[LINE_SIZE];
    (void)dce;
    m.sms_calls++;
    if (m.sms_rc) return m.sms_rc;                  /* the C API refusing before it touches the modem */
    snprintf(line, sizeof(line), "AT+CMGS=\"%s\"", number);
    if (modem_receives(line) != SAYS_PROMPT) return ESP_ERR_TIMEOUT;   /* no '>': nothing more is sent */
    snprintf(line, sizeof(line), "%s\x1A", message);
    switch (modem_receives(line)) {
    case SAYS_OK:    return ESP_OK;
    case SAYS_ERROR: return ESP_FAIL;
    default:         return ESP_ERR_TIMEOUT;
    }
}

#include SMS_CORE_INC

/* len copies of fill in a heap block of exactly len + 1 bytes: a read or a write past the NUL stops the run. */
static char *heap_str(size_t len, char fill)
{
    char *s = malloc(len + 1);
    memset(s, fill, len);
    s[len] = '\0';
    return s;
}

/* The same block without its NUL: the string of a module that forgot to end it. */
static char *heap_unterminated(size_t len, char fill)
{
    char *s = malloc(len);
    memset(s, fill, len);
    return s;
}

/* line is len copies of fill, then a Ctrl-Z, and nothing else. */
static int is_text_then_ctrl_z(const char *line, size_t len, char fill)
{
    if (strlen(line) != len + 1 || line[len] != '\x1A') return 0;
    for (size_t i = 0; i < len; i++) if (line[i] != fill) return 0;
    return 1;
}

/* line is AT+CMGS="<len copies of fill>" and nothing else. */
static int is_destination(const char *line, size_t len, char fill)
{
    static const char head[] = "AT+CMGS=\"";
    size_t h = sizeof(head) - 1;
    if (strlen(line) != h + len + 1 || strncmp(line, head, h) != 0 || line[h + len] != '"') return 0;
    for (size_t i = 0; i < len; i++) if (line[h + i] != fill) return 0;
    return 1;
}

/* One send to a valid destination of a text of len bytes, one send of "hello" to a destination of len characters;
 * the whole exchange is left in m. */
static int send_text(size_t len)
{
    char *msg = heap_str(len, 'x');
    memset(&m, 0, sizeof(m));
    int rc = wrap_modem_sms_send("+33612345678", msg);
    free(msg);
    return rc;
}

static int send_to(size_t len)
{
    char *num = heap_str(len, '7');
    memset(&m, 0, sizeof(m));
    int rc = wrap_modem_sms_send(num, "hello");
    free(num);
    return rc;
}

/* The last line the modem received, as it left: how many lines in all, its length, its last byte. */
static void observe_last_line(void)
{
    if (m.n == 0) { printf("       the modem was not addressed\n"); return; }
    const char *line = m.line[(m.n < 4 ? m.n : 4) - 1];
    size_t len = strlen(line);
    unsigned last = len ? (unsigned char)line[len - 1] : 0;
    printf("       %d line(s) sent, the last one is %zu bytes long and ends with 0x%02X%s\n",
           m.n, len, last, last == 0x1A ? " (Ctrl-Z)" : " (NO Ctrl-Z)");
}

/* The destination line the modem received: its length, and whether the closing quote is there. */
static void observe_destination(void)
{
    if (m.n < 2) { printf("       the modem was not sent a destination\n"); return; }
    size_t len = strlen(m.line[1]);
    printf("       the destination line is %zu bytes long and %s\n", len,
           len && m.line[1][len - 1] == '"' ? "ends with its closing quote" : "has NO closing quote");
}

int main(void)
{
    char name[128];
    setvbuf(stdout, NULL, _IOLBF, 0);   /* an AddressSanitizer stop must not swallow what was already printed */

    printf("[modem_sms_send] nothing is sent after a refused text mode\n");

    memset(&m, 0, sizeof(m));
    CHECK("modem answers as a working one does (the prompt to AT+CMGS): returns 0", wrap_modem_sms_send("+33612345678", "hello") == 0);
    CHECK("  three lines: text mode, destination, text with Ctrl-Z",
          m.n == 3 && !strcmp(m.line[0], "AT+CMGF=1") && !strcmp(m.line[1], "AT+CMGS=\"+33612345678\"") &&
          !strcmp(m.line[2], "hello\x1A"));

    memset(&m, 0, sizeof(m));
    modem_says(0, SAYS_ERROR);
    CHECK("AT+CMGF=1 refused: returns an error", wrap_modem_sms_send("+33612345678", "hello") != 0);
    CHECK("  nothing else was sent: no AT+CMGS, no text, no Ctrl-Z", m.n == 1);

    memset(&m, 0, sizeof(m));
    modem_says(2, SAYS_ERROR);
    CHECK("text refused by the modem: returns -1", wrap_modem_sms_send("+33612345678", "hello") == -1);

    printf("[modem_sms_send] the text goes out only after the '>' prompt of AT+CMGS\n");
    {
        static const char *const texts[] = { "hello", "ATDT0612345678;", "AT+CFUN=0" };
        /* AT+CMGS refused (ERROR, +CMS ERROR: no SIM, no SMSC, a number the network refuses): the modem is still in command mode,
         * and a text sent now is read as a command line - one that starts with AT is executed. */
        for (size_t k = 0; k < sizeof(texts) / sizeof(texts[0]); k++) {
            memset(&m, 0, sizeof(m));
            modem_says(1, SAYS_ERROR);
            int rc = wrap_modem_sms_send("+33612345678", texts[k]);
            snprintf(name, sizeof(name), "AT+CMGS refused, text #%zu: returns -1, two lines only, the text never reaches the modem", k);
            CHECK(name, rc == -1 && m.n == 2 && !strcmp(m.line[0], "AT+CMGF=1"));
        }
        /* A SILENT modem: the driver gives the same timeout for no answer at all as for the prompt, so a version
         * that took that timeout for the prompt sent the text to a modem that had said nothing. */
        for (size_t k = 0; k < sizeof(texts) / sizeof(texts[0]); k++) {
            memset(&m, 0, sizeof(m));
            modem_says(1, SAYS_SILENT);
            int rc = wrap_modem_sms_send("+33612345678", texts[k]);
            snprintf(name, sizeof(name), "AT+CMGS answered by silence, text #%zu: returns -1, the text never reaches the modem", k);
            CHECK(name, rc == -1 && m.n == 2 && !strcmp(m.line[0], "AT+CMGF=1"));
        }
        /* A bare OK is a final result code too: it is not the prompt. */
        memset(&m, 0, sizeof(m));
        modem_says(1, SAYS_OK);
        CHECK("AT+CMGS answered OK, no prompt: returns -1, the text never reaches the modem",
              wrap_modem_sms_send("+33612345678", "ATDT0612345678;") == -1 && m.n == 2);
        /* The driver refusing before it touches the modem (a null handle): not a sent message either. */
        memset(&m, 0, sizeof(m));
        m.sms_rc = 0x103;   /* ESP_ERR_INVALID_STATE */
        CHECK("esp_modem_send_sms failed in the driver: returns -1, only the text mode was sent",
              wrap_modem_sms_send("+33612345678", "hello") == -1 && m.n == 1);
        /* The prompt: the text goes out whole, and the answer to THAT line decides. */
        memset(&m, 0, sizeof(m));
        CHECK("the prompt: returns 0, the text then its Ctrl-Z",
              wrap_modem_sms_send("+33612345678", "hello") == 0 && m.n == 3 && !strcmp(m.line[2], "hello\x1A"));
        memset(&m, 0, sizeof(m));
        modem_says(2, SAYS_SILENT);
        CHECK("the prompt, then silence after the text: returns -1, a message nobody confirmed is not a sent one",
              wrap_modem_sms_send("+33612345678", "hello") == -1 && m.n == 3);
        /* Who puts what on the wire: the text mode goes through esp_modem_at, the send through esp_modem_send_sms, and nothing else
         * writes a line to the modem. */
        memset(&m, 0, sizeof(m));
        CHECK("one esp_modem_at (the text mode) and one esp_modem_send_sms",
              wrap_modem_sms_send("+33612345678", "hello") == 0 && m.at_calls == 1 && m.sms_calls == 1);
    }

    memset(&m, 0, sizeof(m));
    memset(m.answer, 'C', 127);
    CHECK("a 127-byte answer to every command: the send completes, nothing is written past the response buffer",
          wrap_modem_sms_send("+33612345678", "hello") == 0 && m.n == 3);

    printf("[modem_sms_send] a text of up to 160 bytes goes out whole, with its Ctrl-Z\n");
    static const size_t whole[] = { 1, 62, 63, 64, 100, 159, 160 };   /* 62 and 63: where the old buffer ran out */
    for (size_t k = 0; k < sizeof(whole) / sizeof(whole[0]); k++) {
        int rc = send_text(whole[k]);
        snprintf(name, sizeof(name), "%3zu-byte text: returns 0, three lines, the text then its Ctrl-Z, nothing cut", whole[k]);
        CHECK(name, rc == 0 && m.n == 3 && is_text_then_ctrl_z(m.line[2], whole[k], 'x'));
        observe_last_line();
    }

    printf("[modem_sms_send] a longer text is refused, and the modem hears nothing\n");
    static const size_t too_long[] = { 161, 162, 200, 5000 };
    for (size_t k = 0; k < sizeof(too_long) / sizeof(too_long[0]); k++) {
        int rc = send_text(too_long[k]);
        snprintf(name, sizeof(name), "%4zu-byte text: returns -1, not even AT+CMGF=1 is sent", too_long[k]);
        CHECK(name, rc == -1 && m.n == 0);
        observe_last_line();
    }

    printf("[modem_sms_send] a destination of up to 20 characters keeps its closing quote\n");
    static const size_t numbers[] = { 1, 12, 20 };
    for (size_t k = 0; k < sizeof(numbers) / sizeof(numbers[0]); k++) {
        int rc = send_to(numbers[k]);
        snprintf(name, sizeof(name), "%2zu-character destination: returns 0, AT+CMGS=\"...\" whole, the text follows", numbers[k]);
        CHECK(name, rc == 0 && m.n == 3 && !strcmp(m.line[0], "AT+CMGF=1") && is_destination(m.line[1], numbers[k], '7') &&
                    !strcmp(m.line[2], "hello\x1A"));
        observe_destination();
    }

    printf("[modem_sms_send] a longer or an empty destination is refused, and the modem hears nothing\n");
    static const size_t bad_numbers[] = { 0, 21, 22, 53, 54, 100, 1000 };   /* 54: where the old buffer lost the quote */
    for (size_t k = 0; k < sizeof(bad_numbers) / sizeof(bad_numbers[0]); k++) {
        int rc = send_to(bad_numbers[k]);
        snprintf(name, sizeof(name), "%4zu-character destination: returns -1, not even AT+CMGF=1 is sent", bad_numbers[k]);
        CHECK(name, rc == -1 && m.n == 0);
        observe_destination();
    }

    printf("[modem_sms_send] the longest destination and the longest text together\n");
    {
        char *num = heap_str(20, '7');
        char *msg = heap_str(160, 'x');
        memset(&m, 0, sizeof(m));
        int rc = wrap_modem_sms_send(num, msg);
        CHECK("20 characters and 160 bytes: returns 0, the three lines whole",
              rc == 0 && m.n == 3 && is_destination(m.line[1], 20, '7') && is_text_then_ctrl_z(m.line[2], 160, 'x'));
        observe_destination();
        observe_last_line();
        free(num);
        free(msg);
    }

    printf("[modem_sms_send] a missing argument is refused, and the modem hears nothing\n");
    memset(&m, 0, sizeof(m));
    CHECK("no destination: returns -1, nothing sent", wrap_modem_sms_send(NULL, "hello") == -1 && m.n == 0);
    CHECK("no text: returns -1, nothing sent", wrap_modem_sms_send("+33612345678", NULL) == -1 && m.n == 0);

    printf("[modem_sms_send] a byte the modem reads as protocol is refused, and the modem hears nothing\n");
    {
        /* Ctrl-Z ends the text where it stands and what follows reaches the modem as a command line; ESC cancels it. */
        static const char *const bad_texts[] = { "hello\x1A" "world", "\x1A", "hello\x1A", "hello\x1B" "world", "\x1B" };
        for (size_t k = 0; k < sizeof(bad_texts) / sizeof(bad_texts[0]); k++) {
            memset(&m, 0, sizeof(m));
            int rc = wrap_modem_sms_send("+33612345678", bad_texts[k]);
            snprintf(name, sizeof(name), "text #%zu holds 0x%02X: returns -1, not even AT+CMGF=1 is sent", k,
                     (unsigned)(unsigned char)(strchr(bad_texts[k], '\x1A') ? '\x1A' : '\x1B'));
            CHECK(name, rc == -1 && m.n == 0);
        }
        /* A double quote closes AT+CMGS="..." early, a CR or an LF ends the command line there. */
        static const char *const bad_dests[] = { "+3361\"2345678", "+33612345678\"", "\"", "+33612\r345678", "+33612345678\n", "\r\n" };
        for (size_t k = 0; k < sizeof(bad_dests) / sizeof(bad_dests[0]); k++) {
            memset(&m, 0, sizeof(m));
            int rc = wrap_modem_sms_send(bad_dests[k], "hello");
            snprintf(name, sizeof(name), "destination #%zu holds a quote, a CR or an LF: returns -1, nothing sent", k);
            CHECK(name, rc == -1 && m.n == 0);
        }
        /* The destination is a number: an optional '+' first, then digits, nothing else. Seven backspaces and
         * "+CFUN=0;" are 15 characters, none of them a quote, a CR or an LF, and the modem reads each backspace as "erase the
         * character before it": the line AT+CMGS="..." became AT+CFUN=0;" for the modem. */
        static const char *const not_numbers[] = {
            "\b\b\b\b\b\b\b+CFUN=0;", "+3361234567\b", "\b", "\x7F", "+33612345678;", "+336 12345678", "+33-612345678",
            "ATDT0612345678", "*123#", "+33612345678\xff", "33612+345678", "++33612345678", "33612345678+",
            "+",   /* a '+' alone is no number: it has no digit */
        };
        for (size_t k = 0; k < sizeof(not_numbers) / sizeof(not_numbers[0]); k++) {
            memset(&m, 0, sizeof(m));
            int rc = wrap_modem_sms_send(not_numbers[k], "hello");
            snprintf(name, sizeof(name), "destination #%zu is not a number (backspace, ';', space, letter...): returns -1, nothing sent", k);
            CHECK(name, rc == -1 && m.n == 0);
        }
        static const char *const numbers_ok[] = { "0612345678", "+33612345678", "+4915112345678", "112", "+1" };
        for (size_t k = 0; k < sizeof(numbers_ok) / sizeof(numbers_ok[0]); k++) {
            memset(&m, 0, sizeof(m));
            int rc = wrap_modem_sms_send(numbers_ok[k], "hello");
            char want[64];
            snprintf(want, sizeof(want), "AT+CMGS=\"%s\"", numbers_ok[k]);
            snprintf(name, sizeof(name), "destination \"%s\" is a number: returns 0, AT+CMGS=\"...\" whole", numbers_ok[k]);
            CHECK(name, rc == 0 && m.n == 3 && !strcmp(m.line[1], want));
        }
        /* What is NOT refused: other control bytes and quotes in the text, a '+' in the destination. */
        memset(&m, 0, sizeof(m));
        CHECK("a text with a newline, a tab and quotes goes out whole",
              wrap_modem_sms_send("+33612345678", "line1\nline2\t\"q\"") == 0 && m.n == 3 &&
              !strcmp(m.line[2], "line1\nline2\t\"q\"\x1A"));
    }

    /* Last: before the strings were bounded, these two stopped the run instead of failing a check. */
    printf("[modem_sms_send] a string that lost its NUL is read for at most one byte past the limit\n");
    {
        /* Blocks of exactly limit + 1 bytes (161, 21), the most the call may look at: AddressSanitizer stops a read of the
         * 162nd (22nd) byte. A longer block let a call that reads up to 299 (63) bytes go unnoticed. */
        char *raw = heap_unterminated(161, 'x');
        memset(&m, 0, sizeof(m));
        CHECK("a 161-byte text without a NUL: returns -1, nothing sent, nothing read past byte 161",
              wrap_modem_sms_send("+33612345678", raw) == -1 && m.n == 0);
        free(raw);
        raw = heap_unterminated(21, '7');
        memset(&m, 0, sizeof(m));
        CHECK("a 21-byte destination without a NUL: returns -1, nothing sent, nothing read past byte 21",
              wrap_modem_sms_send(raw, "hello") == -1 && m.n == 0);
        free(raw);
    }

    printf("%d check(s), %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
