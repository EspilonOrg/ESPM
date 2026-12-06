/* SPDX-License-Identifier: MIT */
/*
 * GPIO ABI: wrap_gpio_set_dir is EXTRACTED verbatim between the GPIO-CORE
 * markers by run.sh and compiled against a fake gpio_set_direction that records
 * the gpio_mode_t it receives. The module-facing constants are restated
 * from espm.h (GPIO_INPUT=0, GPIO_OUTPUT=1); the fake gpio_mode_t mirrors the
 * ESP-IDF enum (0=DISABLE, 1=INPUT, 2=OUTPUT) - the mismatch is the bug.
 */
#include <errno.h>
/* NOT #include "espm.h": its module-side macros alias the syscall names and change the
 * other blocks of this binary. The two constants are restated here and run.sh greps
 * espm.h to prove they are still those values. */
#define GPIO_INPUT  0
#define GPIO_OUTPUT 1
typedef enum { GPIO_MODE_DISABLE = 0, GPIO_MODE_INPUT = 1, GPIO_MODE_OUTPUT = 2 } gpio_mode_t;
static int g_gsd_n = 0, g_gsd_pin = -1, g_gsd_mode = -1;
static esp_err_t g_gsd_rc = ESP_OK, g_gsl_rc = ESP_OK;
static int g_gsl_n;
static esp_err_t gpio_set_direction(gpio_num_t pin, gpio_mode_t m)
{ g_gsd_n++; g_gsd_pin = (int)pin; g_gsd_mode = (int)m; return g_gsd_rc; }
static esp_err_t gpio_set_level(gpio_num_t pin, uint32_t l) { (void)pin; (void)l; g_gsl_n++; return g_gsl_rc; }

#include GPIO_CORE_INC

static int first_allowed_pin(void)
{ for (int p = 0; p < GPIO_NUM_MAX; p++) if (espm_pin_allowed(p)) return p; return -1; }

static void test_gpio_abi(void)
{
    printf("[gpio] module-facing GPIO_INPUT/OUTPUT -> gpio_mode_t\n");
    int p = first_allowed_pin();
    CHECK("an allowed pin exists", p >= 0);
    if (p < 0) return;
    g_gsd_n = 0; g_gsd_mode = -1;
    CHECK("gpio_set_dir(GPIO_OUTPUT) returns 0", wrap_gpio_set_dir(p, GPIO_OUTPUT) == 0);
    CHECK("GPIO_OUTPUT -> GPIO_MODE_OUTPUT (not INPUT)", g_gsd_mode == GPIO_MODE_OUTPUT);
    CHECK("the allowed pin is passed through", g_gsd_pin == p);
    g_gsd_mode = -1;
    CHECK("gpio_set_dir(GPIO_INPUT) returns 0", wrap_gpio_set_dir(p, GPIO_INPUT) == 0);
    CHECK("GPIO_INPUT -> GPIO_MODE_INPUT (not DISABLE)", g_gsd_mode == GPIO_MODE_INPUT);
    int n = g_gsd_n;
    CHECK("mode 2 -> -EINVAL", wrap_gpio_set_dir(p, 2) == -EINVAL);
    CHECK("mode -1 -> -EINVAL", wrap_gpio_set_dir(p, -1) == -EINVAL);
    CHECK("mode 0x100 -> -EINVAL", wrap_gpio_set_dir(p, 0x100) == -EINVAL);
    CHECK("an invalid mode never reaches the IDF", g_gsd_n == n);
    CHECK("forbidden pin still refused (-1), IDF untouched",
          wrap_gpio_set_dir(-1, GPIO_OUTPUT) == -1 && g_gsd_n == n);
}

/* FIX 2: the IDF's esp_err_t (positive, 0x102 for INVALID_ARG) must never leave a wrapper:
 * mod_jtag tests `< 0`. Input-only pads cannot be an output. The expectation is written here, per
 * target, independently of espm_hwguard.h. */
static int exp_input_only(int p)
{
#if CONFIG_IDF_TARGET_ESP32
    return p >= 34 && p <= 39;
#elif CONFIG_IDF_TARGET_ESP32S2
    return p == 46;
#else
    (void)p; return 0;
#endif
}
static void test_gpio_errno(void)
{
    printf("[gpio] IDF errors come back as negative errno, input-only pads are no output\n");
    g_gsd_rc = g_gsl_rc = ESP_OK;
    int p = first_allowed_pin(), n_io = 0, bad_dir = 0, bad_in = 0, bad_set = 0, bad_get = 0;
    CHECK("an allowed pin exists", p >= 0);
    if (p < 0) return;
    for (int q = 0; q < GPIO_NUM_MAX; q++) {
        if (!espm_pin_allowed(q)) continue;
        int io = exp_input_only(q); n_io += io;
        int d0 = g_gsd_n, l0 = g_gsl_n;
        int r = wrap_gpio_set_dir(q, GPIO_OUTPUT);
        if (io ? (r >= 0 || g_gsd_n != d0) : (r != 0 || g_gsd_n != d0 + 1)) bad_dir++;
        if (wrap_gpio_set_dir(q, GPIO_INPUT) != 0) bad_in++;
        r = wrap_gpio_set(q, 1);
        if (io ? (r >= 0 || g_gsl_n != l0) : (r != 0 || g_gsl_n != l0 + 1)) bad_set++;
        if (wrap_gpio_get(q) < 0) bad_get++;   /* input on an input-only pad stays legal */
    }
    printf("    %d input-only pad(s) on %s\n", n_io, TARGET_NAME);
#if CONFIG_IDF_TARGET_ESP32
    CHECK("classic ESP32: the six pads 34-39 are all allowed pins and all input-only", n_io == 6);
#endif
    CHECK("set_dir(OUTPUT): refused (<0, IDF untouched) on input-only pads, 0 on every other allowed pad", bad_dir == 0);
    CHECK("set_dir(INPUT) is 0 on EVERY allowed pad, input-only included", bad_in == 0);
    CHECK("gpio_set: refused (<0, IDF untouched) on input-only pads, 0 elsewhere", bad_set == 0);
    CHECK("gpio_get on every allowed pad (input-only included) is a level, never an error", bad_get == 0);
    /* IDF error codes: positive esp_err_t -> negative errno, never -EPERM (possession / forbidden pin) */
    g_gsd_rc = ESP_ERR_INVALID_ARG;
    CHECK("set_dir: IDF ESP_ERR_INVALID_ARG (0x102) -> -EINVAL, not the positive 0x102", wrap_gpio_set_dir(p, GPIO_INPUT) == -EINVAL);
    g_gsd_rc = ESP_FAIL;
    CHECK("set_dir: any other IDF failure -> -EIO (negative, not -EPERM)", wrap_gpio_set_dir(p, GPIO_INPUT) == -EIO);
    g_gsd_rc = ESP_OK; g_gsl_rc = ESP_ERR_INVALID_ARG;
    CHECK("gpio_set: IDF ESP_ERR_INVALID_ARG -> -EINVAL (negative)", wrap_gpio_set(p, 1) == -EINVAL);
    g_gsl_rc = ESP_FAIL;
    CHECK("gpio_set: other IDF failure -> -EIO", wrap_gpio_set(p, 1) == -EIO);
    g_gsl_rc = ESP_OK;
    /* a forbidden pin is -EPERM on all three, IDF untouched */
    int fp = -1;
    for (int q = 0; q < GPIO_NUM_MAX; q++) if (!espm_pin_allowed(q)) { fp = q; break; }
    int d0 = g_gsd_n, l0 = g_gsl_n;
    CHECK("forbidden pins (-1, GPIO_NUM_MAX, first in-range forbidden): -EPERM on set_dir/set/get, IDF untouched",
          wrap_gpio_set_dir(-1, GPIO_OUTPUT) == -EPERM && wrap_gpio_set(-1, 1) == -EPERM && wrap_gpio_get(-1) == -EPERM &&
          wrap_gpio_set(GPIO_NUM_MAX, 1) == -EPERM && wrap_gpio_get(GPIO_NUM_MAX) == -EPERM &&
          (fp < 0 || (wrap_gpio_set_dir(fp, GPIO_OUTPUT) == -EPERM && wrap_gpio_set(fp, 1) == -EPERM && wrap_gpio_get(fp) == -EPERM)) &&
          g_gsd_n == d0 && g_gsl_n == l0);
}
