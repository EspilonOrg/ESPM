/* SPDX-License-Identifier: MIT */
/*
 * ESPM - hardware guards (PRIVATE header, src/ only).
 *
 * Two things live here, both kept free of ESP-IDF includes on purpose so that
 * the very same code is compiled by the host tests (test_host/):
 *
 *   1. espm_pin_allowed(): the per-SoC table of GPIO pins a module may never
 *      drive (SPI flash / PSRAM bus, pins not bonded out).
 *   2. The bus ownership table: (bus type, index) -> owning module slot, so a
 *      second module asking for a bus another module holds is refused instead
 *      of silently "succeeding" over it.
 *
 * Not installed in include/, not part of the ABI: adding a bus type here does
 * not change the shape of espm_sys_t.
 */
#ifndef ESPM_HWGUARD_H
#define ESPM_HWGUARD_H

#include <stdbool.h>
#include <stdint.h>
#include <errno.h>

/* GPIO_NUM_MAX: an enum constant in ESP-IDF (soc/gpio_num.h); the host tests
 * define it as a macro and set ESPM_HWGUARD_HOST instead. */
#ifndef ESPM_HWGUARD_HOST
#include "soc/gpio_num.h"
/* Capability macros of the DAC / PCNT blocks (SOC_DAC_SUPPORTED, SOC_PCNT_SUPPORTED): without
 * this include they would silently read as 0 and a classic ESP32 would answer
 * -ENOTSUP. The host tests pass them with -D, per target. */
#include "soc/soc_caps.h"
#endif

/* ── 1. Pin table ───────────────────────────────────────────
 *
 * Checked against ESP-IDF soc_caps.h (v5.x) and the
 * configs/ sdkconfigs (see docs/ESPM.md "GPIO guard by target" too):
 *
 *   target   GPIO_NUM_MAX  refused here
 *   ESP32    40   6-11 flash bus; 24,28-31 not bonded out;
 *                 16,17 only when CONFIG_SPIRAM (WROVER PSRAM)
 *   ESP32-S3 49   22-25 do not exist; 26-32 flash/PSRAM bus;
 *                 33-37 when octal PSRAM or octal flash
 *   ESP32-S2 47   same shape as the S3
 *   ESP32-C3 22   11 VDD_SPI, 12-17 flash bus
 *   ESP32-C6 31   24-30 flash bus (24 CS0 .. 30 D, 27 VDD_SPI)
 *
 * Deliberately NOT refused: S3/C3/C6 USB-Serial-JTAG pins (S3 19/20, C3 18/19,
 * C6 12/13). Driving them drops the USB console, it does not damage the
 * device, and the USB platform legitimately reclaims them.
 *
 * Also refused: the pins the firmware itself drives, taken from the build
 * configuration. The console UART TX/RX pins when the console is a UART, and
 * on a GPRS build the modem TX, RX, PWRKEY, power-enable and reset pins
 * (CONFIG_GPRS_*_PIN). A modem pin that the fctry NVS overrides at run time is
 * not known here.
 *
 * GPIO_NUM_MAX comes from ESP-IDF (driver/gpio.h, soc/gpio_num.h) in the
 * firmware build and from the test harness on the host.
 */
#ifndef ESPM_HWGUARD_HOST
  #if defined(CONFIG_ESP_CONSOLE_UART) && !defined(ESPM_CONSOLE_TX_PIN)
    #if defined(CONFIG_ESP_CONSOLE_UART_TX_GPIO)
      #define ESPM_CONSOLE_TX_PIN CONFIG_ESP_CONSOLE_UART_TX_GPIO
      #define ESPM_CONSOLE_RX_PIN CONFIG_ESP_CONSOLE_UART_RX_GPIO
    #elif CONFIG_IDF_TARGET_ESP32
      #define ESPM_CONSOLE_TX_PIN 1
      #define ESPM_CONSOLE_RX_PIN 3
    #elif CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S2
      #define ESPM_CONSOLE_TX_PIN 43
      #define ESPM_CONSOLE_RX_PIN 44
    #elif CONFIG_IDF_TARGET_ESP32C3
      #define ESPM_CONSOLE_TX_PIN 21
      #define ESPM_CONSOLE_RX_PIN 20
    #elif CONFIG_IDF_TARGET_ESP32C6
      #define ESPM_CONSOLE_TX_PIN 16
      #define ESPM_CONSOLE_RX_PIN 17
    #endif
  #endif
  #if defined(CONFIG_NETWORK_GPRS) && !defined(ESPM_MODEM_UART_NUM)
    #define ESPM_MODEM_UART_NUM  1                    /* components/comm/gprs.c runs the modem on UART_NUM_1 */
    #define ESPM_MODEM_PIN_A     CONFIG_GPRS_TXD_PIN
    #define ESPM_MODEM_PIN_B     CONFIG_GPRS_RXD_PIN
    #define ESPM_MODEM_PIN_C     CONFIG_GPRS_PWR_KEY
    #define ESPM_MODEM_PIN_D     CONFIG_GPRS_PWR_EN
    #define ESPM_MODEM_PIN_E     CONFIG_GPRS_RESET_PIN
  #endif
#endif
/* The host tests set these on the command line; unset means "none". */
#ifndef ESPM_CONSOLE_TX_PIN
  #define ESPM_CONSOLE_TX_PIN (-1)
  #define ESPM_CONSOLE_RX_PIN (-1)
#endif
#ifndef ESPM_MODEM_UART_NUM
  #define ESPM_MODEM_UART_NUM (-1)
  #define ESPM_MODEM_PIN_A (-1)
  #define ESPM_MODEM_PIN_B (-1)
  #define ESPM_MODEM_PIN_C (-1)
  #define ESPM_MODEM_PIN_D (-1)
  #define ESPM_MODEM_PIN_E (-1)
#endif

/* True for a pin the firmware drives itself (console UART, modem). */
#if CONFIG_IDF_TARGET_ESP32
  #ifdef ESPM_HWGUARD_HOST
extern uint32_t g_espm_pkg_ver_host;              /* the tests set the package they model */
  #else
extern uint32_t esp_efuse_get_pkg_ver(void);      /* esp_efuse.h; read from the eFuses, 0 = plain D0WD */
  #endif
#endif

static inline bool espm_pin_firmware_owned(int pin)
{
    if (pin < 0) return false;
    return pin == ESPM_CONSOLE_TX_PIN || pin == ESPM_CONSOLE_RX_PIN ||
           pin == ESPM_MODEM_PIN_A || pin == ESPM_MODEM_PIN_B || pin == ESPM_MODEM_PIN_C ||
           pin == ESPM_MODEM_PIN_D || pin == ESPM_MODEM_PIN_E;
}

static inline bool espm_pin_allowed(int pin)
{
    if (pin < 0 || pin >= GPIO_NUM_MAX) return false;
    if (espm_pin_firmware_owned(pin)) return false;
#if CONFIG_IDF_TARGET_ESP32
    if (pin >= 6 && pin <= 11) return false;
    if (pin == 24 || (pin >= 28 && pin <= 31)) return false;
  #if CONFIG_SPIRAM
    if (pin == 16 || pin == 17) return false;
  #endif
  #ifdef ESPM_HWGUARD_HOST
    /* the packages with flash or PSRAM inside carry it on 16/17 (and the PICO-V3 flash write-protect on 18) */
    if (g_espm_pkg_ver_host == 2 || g_espm_pkg_ver_host == 4 || g_espm_pkg_ver_host == 5 ||
        g_espm_pkg_ver_host == 6 || g_espm_pkg_ver_host == 7) {
        if (pin == 16 || pin == 17) return false;
        if (g_espm_pkg_ver_host == 6 && pin == 18) return false;
    }
  #else
    {
        uint32_t pkg = esp_efuse_get_pkg_ver();   /* EFUSE_RD_CHIP_VER_PKG_ESP32*: 2 D2WD, 4 U4WDH, 5 PICO-D4, 6 PICO-V3-02, 7 D0WDR2-V3 */
        if (pkg == 2 || pkg == 4 || pkg == 5 || pkg == 6 || pkg == 7) {
            if (pin == 16 || pin == 17) return false;
            if (pkg == 6 && pin == 18) return false;
        }
    }
  #endif
#elif CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S2
    if (pin >= 22 && pin <= 32) return false;
  #if CONFIG_SPIRAM_MODE_OCT || CONFIG_ESPTOOLPY_OCT_FLASH
    if (pin >= 33 && pin <= 37) return false;
  #endif
#elif CONFIG_IDF_TARGET_ESP32C3
    if (pin >= 11 && pin <= 17) return false;
#elif CONFIG_IDF_TARGET_ESP32C6
    if (pin >= 24 && pin <= 30) return false;
#else
  #error "espm_hwguard.h: no forbidden-pin table for this target, add one"
#endif
    return true;
}

/* A pad that exists and is allowed but has NO output driver: ESP32 GPIO34-39 and
 * ESP32-S2 GPIO46 are input-only (GPIO_IS_VALID_OUTPUT_GPIO is false for them).
 * They stay legal as inputs; a direction OUTPUT / a level write is refused. */
static inline bool espm_pin_can_output(int pin)
{
    if (!espm_pin_allowed(pin)) return false;
#if CONFIG_IDF_TARGET_ESP32
    if (pin >= 34 && pin <= 39) return false;
#elif CONFIG_IDF_TARGET_ESP32S2
    if (pin == 46) return false;
#endif
    return true;
}

/* ── 2. Bus ownership table ─────────────────────────────────
 *
 * owner[type][index], one byte per bus:
 *   0                FREE         driver not installed, claimable
 *   slot + 1         HELD         held by that module, driver installed by it
 *   ESPM_BUS_DIRTY   DIRTY        owner gone, driver STILL installed with the
 *                                 owner's state in it
 *   ESPM_BUS_QUARANTINED          driver removal failed: refuses every claim
 *                                 until reboot
 * Allowed moves: HELD->DIRTY (end of teardown, table only, never blocks),
 * DIRTY->FREE/HELD (claim: driver removed FIRST, then reinstalled by the new
 * owner), DIRTY->QUARANTINED (removal failed), HELD->HELD same owner
 * (idempotent). HELD(A)->HELD(B) or FREE without DIRTY is forbidden.
 *
 * The table itself is plain data with no locking: the registry owns the
 * single instance and calls these under its own mutex. New bus types are
 * appended (family by family).
 */
#define ESPM_BUS_DIRTY        0xFE
#define ESPM_BUS_QUARANTINED  0xFF
typedef enum {
    ESPM_BUS_UART = 0,
    ESPM_BUS_I2C,
    ESPM_BUS_SPI,
    ESPM_BUS_ADC,      /* index = ADC unit - 1 (granularity = the unit) */
    ESPM_BUS_TWAI,     /* index = controller */
    ESPM_BUS_RMT_TX,   /* index = logical TX slot (NOT the hardware channel) */
    ESPM_BUS_RMT_RX,   /* index = logical RX slot */
    ESPM_BUS_ONEWIRE,  /* index = line (owns 2 hardware RMT channels itself) */
    ESPM_BUS_DAC,      /* index = DAC channel (GPIO25=0, GPIO26=1 on the ESP32) */
    ESPM_BUS_PWM,      /* index = LEDC channel (low-speed mode) */
    ESPM_BUS_PCNT,     /* index = LOGICAL pulse-counter unit 0..3 */
    ESPM_BUS_TYPE_COUNT
} espm_bus_type_t;

#define ESPM_BUS_INDEX_MAX   8

typedef struct {
    uint8_t owner[ESPM_BUS_TYPE_COUNT][ESPM_BUS_INDEX_MAX];
} espm_bus_table_t;

/* Return codes (negative errno, distinct from the generic -1 of the syscalls):
 *   0        claimed (or already held by the same owner: idempotent)
 *   -EBUSY   held by another module
 *   -EINVAL  unknown type or index out of range
 *   -EPERM   (from the gate) forbidden pin, or caller is not attributable to a
 *            module, so its claim could never be released */
static inline int espm_bus_claim(espm_bus_table_t *t, int type, int index,
                                 uint8_t owner)
{
    if (!t || owner == 0 || type < 0 || type >= ESPM_BUS_TYPE_COUNT ||
        index < 0 || index >= ESPM_BUS_INDEX_MAX) return -EINVAL;
    uint8_t cur = t->owner[type][index];
    if (cur != 0 && cur != owner) return -EBUSY;
    t->owner[type][index] = owner;
    return 0;
}

/* End of a module's teardown: every bus it holds goes HELD -> DIRTY. Table
 * only, no peripheral call, so it is safe on the panic trampoline. The driver
 * is removed later, by the next claimer. Returns how
 * many buses were marked. */
static inline int espm_bus_dirty_owner(espm_bus_table_t *t, uint8_t owner)
{
    int n = 0;
    if (!t || owner == 0 || owner >= ESPM_BUS_DIRTY) return 0;
    for (int ty = 0; ty < ESPM_BUS_TYPE_COUNT; ty++)
        for (int i = 0; i < ESPM_BUS_INDEX_MAX; i++)
            if (t->owner[ty][i] == owner) { t->owner[ty][i] = ESPM_BUS_DIRTY; n++; }
    return n;
}

/* Owner-resolving claim, implemented in espm_registry.c: attributes the
 * calling task to a module (main task, borrowing dispatcher, or child) and
 * claims under the registry mutex. A DIRTY bus is cleaned here (driver
 * removed, may block: syscall context only). *fresh is set true only when
 * THIS call took the claim, so a failed bring-up gives back exactly that and
 * nothing else (no snapshot taken before the gate). */
extern int espm_registry_bus_claim(int type, int index, bool *fresh);

/* Remove the peripheral driver of (type, index), bounded, idempotent. 0 on
 * success (or nothing installed). Provided by espm_syscall.c. BLOCKING: never
 * from on_module_killed or _finish_teardown (panic trampoline). */
extern int espm_bus_driver_delete(int type, int index);

/* Does the calling task's module hold (type, index) and is it alive? Out of
 * range index, unattributable caller or a dying module: false. */
extern bool espm_registry_bus_held(int type, int index);

/* Give (type, index) back, only if the calling task's module holds it. */
extern void espm_registry_bus_release(int type, int index);

/* ── 3. Gates called by the syscall wrappers ────────────────
 * Pin check FIRST, claim second: a refused pin must not leave a claim behind.
 * -1 is ESP-IDF's "keep the current pin" for UART only. */
/* UART number of the operator console, -1 when the console is not a UART
 * (USB-Serial-JTAG). The host tests define it on the command line. */
#ifndef ESPM_CONSOLE_UART_NUM
  #if !defined(ESPM_HWGUARD_HOST) && defined(CONFIG_ESP_CONSOLE_UART) && defined(CONFIG_ESP_CONSOLE_UART_NUM)
    #define ESPM_CONSOLE_UART_NUM CONFIG_ESP_CONSOLE_UART_NUM
  #else
    #define ESPM_CONSOLE_UART_NUM (-1)
  #endif
#endif

/* High-power ports only: the LP ones (C6 LP_UART, LP_I2C) are refused by the drivers, after the port was already configured. */
#ifndef SOC_HP_I2C_NUM
  #error "espm_hwguard.h: SOC_HP_I2C_NUM missing (soc_caps.h, or -D on the host)"
#endif
#ifndef SOC_UART_HP_NUM
  #error "espm_hwguard.h: SOC_UART_HP_NUM missing (soc_caps.h, or -D on the host)"
#endif
#define ESPM_I2C_PORTS   ((int)(SOC_HP_I2C_NUM))
#define ESPM_UART_PORTS  ((int)(SOC_UART_HP_NUM))

/* *fresh: see espm_registry_bus_claim. Always written (false on failure). */
static inline int espm_hw_gate_uart_x(int port, int tx_pin, int rx_pin, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (port < 0 || port >= ESPM_UART_PORTS || port >= ESPM_BUS_INDEX_MAX) return -EINVAL;
    /* the console port and the modem port of a GPRS build belong to the firmware */
    if (port == ESPM_CONSOLE_UART_NUM || port == ESPM_MODEM_UART_NUM) return -EPERM;
    if (tx_pin != -1 && !espm_pin_allowed(tx_pin)) return -EPERM;
    if (rx_pin != -1 && !espm_pin_allowed(rx_pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_UART, port, fresh);
}

static inline int espm_hw_gate_i2c_x(int port, int sda_pin, int scl_pin, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (port < 0 || port >= ESPM_I2C_PORTS || port >= ESPM_BUS_INDEX_MAX) return -EINVAL;
    if (!espm_pin_allowed(sda_pin) || !espm_pin_allowed(scl_pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_I2C, port, fresh);
}

static inline int espm_hw_gate_uart(int port, int tx_pin, int rx_pin)
{ return espm_hw_gate_uart_x(port, tx_pin, rx_pin, NULL); }

static inline int espm_hw_gate_i2c(int port, int sda_pin, int scl_pin)
{ return espm_hw_gate_i2c_x(port, sda_pin, scl_pin, NULL); }

/* Outcome of the driver bring-up that follows a successful gate. If it failed
 * and THIS call took the claim (took_claim, from the gate's *fresh), hand the
 * port back: the driver is not installed, so a claim kept until unload would
 * lock every other module out of a port nobody is using. If the module
 * already held the port from an earlier successful init, that init still
 * stands and the claim is kept. Returns rc unchanged. */
static inline int espm_hw_init_result(int type, int index, bool took_claim, int rc)
{
    if (rc != 0 && took_claim) espm_registry_bus_release(type, index);
    return rc;
}

/* First line of every transfer syscall (uart/i2c read/write, spi, ...): the
 * caller must hold the bus AND its module must be alive. -EPERM otherwise. */
static inline int espm_hw_io_check(int type, int index)
{
    return espm_registry_bus_held(type, index) ? 0 : -EPERM;
}

/* ── 4. SPI ──────────────────
 *
 * SPI1_HOST (numeric value 0 in ESP-IDF's spi_host_device_t) is the
 * flash/PSRAM bus on every target this firmware builds for; refused exactly
 * like a flash GPIO, -EPERM, never touched. SPI2_HOST (value 1) is general
 * purpose and exists on every target including C3/C6; SPI3_HOST (value 2)
 * exists only on classic ESP32/S2/S3. A claim on a host the chip does not
 * have fails naturally inside spi_bus_initialize (ESP_ERR_INVALID_ARG), so
 * this gate does not need a second, per-chip "does this host exist" table.
 *
 * Not verified on hardware: the original specification names the forbidden/allowed
 * hosts "SPI0/SPI1 forbidden, SPI2/SPI3 allowed" using the hardware
 * peripheral names (ESP32 classic: SPI0 and SPI1 are both wired to
 * flash/PSRAM, HSPI and VSPI are general purpose), not ESP-IDF's numeric
 * spi_host_device_t values (SPI1_HOST=0, SPI2_HOST=1, SPI3_HOST=2 - where
 * value 1, "SPI2_HOST", is the ONLY general-purpose host that exists on
 * C3/C6). Forbidding numeric values 0 AND 1 would leave C3/C6 with zero
 * usable SPI host, which cannot be the intent. This gate forbids numeric
 * value 0 only (SPI1_HOST) and allows 1 and 2. This mapping is an open point:
 * confirm it before a module author is told "host 1 is refused". */
#define ESPM_SPI_HOST_FLASH     0
#define ESPM_SPI_PAYLOAD_MAX    4096u

static inline int espm_hw_gate_spi_x(int host, int mosi_pin, int miso_pin,
                                      int sclk_pin, uint8_t mode, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (host < 0 || host >= ESPM_BUS_INDEX_MAX) return -EINVAL;
    if (mode > 3) return -EINVAL;
    if (host == ESPM_SPI_HOST_FLASH) return -EPERM;
    if (!espm_pin_allowed(mosi_pin) || !espm_pin_allowed(miso_pin) ||
        !espm_pin_allowed(sclk_pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_SPI, host, fresh);
}

static inline int espm_hw_gate_spi(int host, int mosi_pin, int miso_pin,
                                    int sclk_pin, uint8_t mode)
{ return espm_hw_gate_spi_x(host, mosi_pin, miso_pin, sclk_pin, mode, NULL); }

/* Every spi_transfer checks possession, cs_pin (unless -1, meaning
 * the module drives CS itself) and the payload
 * cap BEFORE touching the bus. Kept here rather than in espm_syscall.c so the
 * host tests can prove it without linking any real SPI driver, same
 * reasoning as espm_hw_io_check above. */
static inline int espm_hw_spi_check_transfer(int host, int cs_pin, size_t len)
{
    int chk = espm_hw_io_check(ESPM_BUS_SPI, host);
    if (chk != 0) return chk;
    if (cs_pin != -1 && !espm_pin_allowed(cs_pin)) return -EPERM;
    if (len > ESPM_SPI_PAYLOAD_MAX) return -EINVAL;
    return 0;
}

/* i2c_xfer argument gate. wlen/rlen are capped so the
 * (int)(wlen + rlen) success return can never overflow into a negative value
 * that a module would read as an errno. Possession is checked first. */
#define ESPM_I2C_XFER_MAX       4096u

static inline int espm_hw_i2c_check_xfer(int port, uint8_t addr,
                                          const void *wbuf, size_t wlen,
                                          const void *rbuf, size_t rlen)
{
    int chk = espm_hw_io_check(ESPM_BUS_I2C, port);
    if (chk != 0) return chk;
    if (wlen > ESPM_I2C_XFER_MAX || rlen > ESPM_I2C_XFER_MAX) return -EINVAL;
    if ((wlen == 0 && rlen == 0) || addr > 0x7F) return -EINVAL;
    if ((wlen > 0 && !wbuf) || (rlen > 0 && !rbuf)) return -EINVAL;
    return 0;
}

/* ── 5. ADC ────────
 *
 * Ownership granularity is the UNIT (ESP-IDF's oneshot driver hands out one
 * handle per unit, shared by all its channels): a second module configuring
 * another channel of a unit the first one holds gets -EBUSY. The unit sits in
 * the bus table as (ESPM_BUS_ADC, unit - 1), so it follows the same
 * HELD -> DIRTY -> driver-removed-at-next-claim life as UART/I2C/SPI (no
 * blocking removal on the dispatcher or the panic path). ADC is not a "bus",
 * the table is only reused for its possession rules.
 *
 * Channel numbers are the ESP-IDF ones, NOT GPIO numbers: the per-target
 * channel -> GPIO map below is written from soc/<target>/include/soc/adc_channel.h
 * (decision table) and feeds the same forbidden-pin check as every other
 * peripheral. Unit 2 does not exist on the C6 (0 channels).
 *
 * Error codes (negative errno, same convention as the master calls):
 *   -EINVAL    unit not 1/2, channel not on this target, atten not 0..3
 *   -EPERM     the channel's pin is forbidden, or (read) the caller does not
 *              hold the unit / is not attributable to a live module
 *   -EBUSY     (init) the unit is held by another module
 *   -ENODEV    (read) the unit is held but this channel was never configured
 *   -ENOTSUP   (read_mv) no calibration for this channel+atten on this
 *              silicon: NEVER a default-Vref guess, see espm_syscall.c
 *   -ERANGE    (read_mv) raw reading at full scale: saturated, the real
 *              voltage is AT LEAST what the code says, so no millivolt value
 *   -EAGAIN    (read) driver could not get the ADC in time (ADC2 while WiFi
 *              holds it on the classic ESP32): retry
 *   -EIO       any other driver failure
 * adc_init returns 0 (calibrated) or 1 (ready, NO calibration) on success. */
#define ESPM_ADC_UNITS        2
#define ESPM_ADC_CH_MAX       10
#define ESPM_ADC_ATTEN_MAX    3
#define ESPM_ADC_BITS         12
#define ESPM_ADC_RAW_MAX      ((1 << ESPM_ADC_BITS) - 1)

/* Number of channels of `unit` (1 or 2) on this target, 0 if it has none. */
static inline int espm_adc_nchan(int unit)
{
#if CONFIG_IDF_TARGET_ESP32
    return unit == 1 ? 8 : unit == 2 ? 10 : 0;
#elif CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S2
    return (unit == 1 || unit == 2) ? 10 : 0;
#elif CONFIG_IDF_TARGET_ESP32C3
    return unit == 1 ? 5 : 0;      /* ADC2 exists but adc_oneshot refuses it on the C3 */
#elif CONFIG_IDF_TARGET_ESP32C6
    return unit == 1 ? 7 : 0;
#else
  #error "espm_hwguard.h: no ADC channel table for this target, add one"
#endif
}

/* GPIO of (unit, channel), -1 if the pair does not exist on this target. */
static inline int espm_adc_pin(int unit, int channel)
{
    if (channel < 0 || channel >= espm_adc_nchan(unit)) return -1;
#if CONFIG_IDF_TARGET_ESP32
    static const int8_t u1[8]  = { 36, 37, 38, 39, 32, 33, 34, 35 };
    static const int8_t u2[10] = { 4, 0, 2, 15, 13, 12, 14, 27, 25, 26 };
    return unit == 1 ? u1[channel] : u2[channel];
#elif CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S2
    return (unit == 1 ? 1 : 11) + channel;
#elif CONFIG_IDF_TARGET_ESP32C3
    return unit == 1 ? channel : 5;
#elif CONFIG_IDF_TARGET_ESP32C6
    return channel;
#endif
}

/* adc_init gate: range checks, forbidden pin, THEN the unit claim. */
static inline int espm_hw_gate_adc_x(int unit, int channel, int atten, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (unit < 1 || unit > ESPM_ADC_UNITS) return -EINVAL;
    if (channel < 0 || channel >= espm_adc_nchan(unit)) return -EINVAL;
    if (atten < 0 || atten > ESPM_ADC_ATTEN_MAX) return -EINVAL;
    if (!espm_pin_allowed(espm_adc_pin(unit, channel))) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_ADC, unit - 1, fresh);
}

/* First line of adc_read_raw / adc_read_mv: range, then possession. */
static inline int espm_hw_adc_check_read(int unit, int channel)
{
    if (unit < 1 || unit > ESPM_ADC_UNITS) return -EINVAL;
    if (channel < 0 || channel >= espm_adc_nchan(unit)) return -EINVAL;
    return espm_hw_io_check(ESPM_BUS_ADC, unit - 1);
}

/* ── 6. TWAI / RMT / 1-Wire ──
 *
 * Possession: four bus types. The RMT slot index is LOGICAL: the IDF
 * picks the hardware channel, the module never sees it. A 1-Wire line is its
 * own entry and allocates its two hardware channels itself; when the hardware
 * pool is empty the init answers -ENOSPC.
 *
 * Error codes (negative errno, never a literal -1 / -2 in this header):
 *   -EINVAL    index out of range, impossible pin (-1, input-only pin used as
 *              an output, tx == rx), bitrate / resolution / timeout out of
 *              range, malformed RMT train
 *   -EPERM     forbidden pin, or (transfer) not held / module dying
 *   -EBUSY     held by another module, or re-init with DIFFERENT parameters
 *   -ENOTSUP   TWAI bitrate that exists in the ABI table but has no preset on
 *              this target
 *   -ENOSPC    RMT hardware channel pool exhausted
 *   -ENETDOWN  TWAI not RUNNING (bus-off / recovering / stopped)
 *   -EOVERFLOW RMT receive truncated
 *   -ENODEV    1-Wire: no presence seen
 *   -ETIMEDOUT the caller's delay elapsed
 *   -EAGAIN    an internal lock was not obtained in its bound, or the driver-removal guard
 *   -EIO       any other driver failure / line fault */
#define ESPM_HW_TIMEOUT_MAX_MS   5000u   /* above this -EINVAL, never clamped silently */

#if CONFIG_IDF_TARGET_ESP32
  #define ESPM_TWAI_CONTROLLERS  1
  #define ESPM_RMT_TX_SLOTS      8
  #define ESPM_RMT_RX_SLOTS      8
  #define ESPM_ONEWIRE_LINES     4
#elif CONFIG_IDF_TARGET_ESP32S3
  #define ESPM_TWAI_CONTROLLERS  1
  #define ESPM_RMT_TX_SLOTS      4
  #define ESPM_RMT_RX_SLOTS      4
  #define ESPM_ONEWIRE_LINES     4
#elif CONFIG_IDF_TARGET_ESP32S2
  #define ESPM_TWAI_CONTROLLERS  1
  #define ESPM_RMT_TX_SLOTS      4
  #define ESPM_RMT_RX_SLOTS      4
  #define ESPM_ONEWIRE_LINES     2
#elif CONFIG_IDF_TARGET_ESP32C3
  #define ESPM_TWAI_CONTROLLERS  1
  #define ESPM_RMT_TX_SLOTS      2
  #define ESPM_RMT_RX_SLOTS      2
  #define ESPM_ONEWIRE_LINES     2
#elif CONFIG_IDF_TARGET_ESP32C6
  #define ESPM_TWAI_CONTROLLERS  2
  #define ESPM_RMT_TX_SLOTS      2
  #define ESPM_RMT_RX_SLOTS      2
  #define ESPM_ONEWIRE_LINES     2
#else
  #error "espm_hwguard.h: no TWAI/RMT/1-Wire table for this target, add one"
#endif
#if ESPM_RMT_TX_SLOTS > ESPM_BUS_INDEX_MAX || ESPM_RMT_RX_SLOTS > ESPM_BUS_INDEX_MAX || \
    ESPM_ONEWIRE_LINES > ESPM_BUS_INDEX_MAX || ESPM_TWAI_CONTROLLERS > ESPM_BUS_INDEX_MAX
  #error "ESPM_BUS_INDEX_MAX too small for the TWAI / RMT / 1-Wire tables"
#endif

/* The RMT group clock is not divided (esp_driver_rmt/src/rmt_common.c: 80 MHz on every target here) and the channel divider is 1..256
 * (HAL_ASSERT in hal/<chip>/rmt_ll.h, an abort in firmware code): the lowest resolution is 80 MHz / 256. */
#define ESPM_RMT_GROUP_CLK_HZ    80000000u
#define ESPM_RMT_DIV_MAX         256u
#define ESPM_RMT_RES_MIN_HZ      (ESPM_RMT_GROUP_CLK_HZ / ESPM_RMT_DIV_MAX)
#define ESPM_RMT_RES_MAX_HZ      ESPM_RMT_GROUP_CLK_HZ
/* The glitch filter register holds at most 255 cycles of the 80 MHz filter clock (RMT_LL_MAX_FILTER_VALUE): 255 * 12.5 ns. */
#define ESPM_RMT_FILTER_MAX_NS   3187u
#define ESPM_RMT_TICKS_MAX       32767u   /* 15-bit duration field */

/* Can this GPIO drive an output? ESP32 classic 34-39 and S2 46 are input-only
 * (soc_caps.h SOC_GPIO_VALID_OUTPUT_GPIO_MASK). Range is left to
 * espm_pin_allowed(): an out-of-range pin is forbidden (-EPERM), not impossible. */
static inline bool espm_pin_output_capable(int pin)
{
#if CONFIG_IDF_TARGET_ESP32
    return !(pin >= 34 && pin <= 39);
#elif CONFIG_IDF_TARGET_ESP32S2
    return pin != 46;
#else
    (void)pin;
    return true;
#endif
}

/* -EINVAL for an impossible pin, 0 otherwise. */
static inline int espm_hw_l3_pin_invalid(int pin, bool need_output)
{
    if (pin < 0) return -EINVAL;
    if (need_output && !espm_pin_output_capable(pin)) return -EINVAL;
    return 0;
}

/* The 14 bitrates the ABI accepts. Whether THIS
 * target has a preset for one is decided in espm_syscall.c (-ENOTSUP). */
static inline bool espm_twai_bitrate_valid(uint32_t bps)
{
    static const uint32_t ok[14] = { 1000, 5000, 10000, 12500, 16000, 20000, 25000,
        50000, 100000, 125000, 250000, 500000, 800000, 1000000 };
    for (int i = 0; i < 14; i++) if (ok[i] == bps) return true;
    return false;
}

/* timing_rc: what the wrapper's preset lookup said (0, or -ENOTSUP). Order:
 * arguments (-EINVAL), pin filter (-EPERM), preset (-ENOTSUP), THEN the claim,
 * so no refusal leaves a claim behind. */
static inline int espm_hw_gate_twai_x(int controller, int tx_pin, int rx_pin,
                                       uint32_t bps, int timing_rc, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (controller < 0 || controller >= ESPM_TWAI_CONTROLLERS) return -EINVAL;
    if (!espm_twai_bitrate_valid(bps)) return -EINVAL;
    if (espm_hw_l3_pin_invalid(tx_pin, true) || espm_hw_l3_pin_invalid(rx_pin, false) ||
        tx_pin == rx_pin) return -EINVAL;
    if (!espm_pin_allowed(tx_pin) || !espm_pin_allowed(rx_pin)) return -EPERM;
    if (timing_rc != 0) return timing_rc;
    return espm_registry_bus_claim(ESPM_BUS_TWAI, controller, fresh);
}

static inline int espm_hw_gate_rmt_tx_x(int slot, int pin, uint32_t res_hz, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (slot < 0 || slot >= ESPM_RMT_TX_SLOTS) return -EINVAL;
    if (espm_hw_l3_pin_invalid(pin, true)) return -EINVAL;
    if (res_hz < ESPM_RMT_RES_MIN_HZ || res_hz > ESPM_RMT_RES_MAX_HZ) return -EINVAL;
    if (!espm_pin_allowed(pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_RMT_TX, slot, fresh);
}

static inline int espm_hw_gate_rmt_rx_x(int slot, int pin, uint32_t res_hz,
                                         uint32_t min_ns, uint32_t max_ns, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (slot < 0 || slot >= ESPM_RMT_RX_SLOTS) return -EINVAL;
    if (espm_hw_l3_pin_invalid(pin, false)) return -EINVAL;
    if (res_hz < ESPM_RMT_RES_MIN_HZ || res_hz > ESPM_RMT_RES_MAX_HZ) return -EINVAL;
    if (max_ns == 0 || min_ns >= max_ns || min_ns > ESPM_RMT_FILTER_MAX_NS) return -EINVAL;
    uint64_t ticks = ((uint64_t)max_ns * res_hz) / 1000000000ull;
    if (ticks == 0 || ticks > ESPM_RMT_TICKS_MAX) return -EINVAL;
    if (!espm_pin_allowed(pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_RMT_RX, slot, fresh);
}

static inline int espm_hw_gate_onewire_x(int line, int pin, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (line < 0 || line >= ESPM_ONEWIRE_LINES) return -EINVAL;
    if (espm_hw_l3_pin_invalid(pin, true)) return -EINVAL;
    if (!espm_pin_allowed(pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_ONEWIRE, line, fresh);
}

/* ── 7. DAC / PWM (LEDC) / PCNT ──
 *
 * Possession: three bus types. DAC index = channel, PWM index = LEDC
 * channel (low-speed mode), PCNT index = a LOGICAL unit 0..3 (uniform, even
 * where the silicon has 8). The LEDC timer is NOT a bus entry: it is internal
 * shared state of the PWM block (timers 1..3, timer 0 is reserved for the
 * camera XCLK on every target).
 *
 * Capability is answered FIRST, before any argument check: a chip without the
 * peripheral says -ENOTSUP even for an invalid argument, so a module can probe
 * with dac_init(0) / pcnt_init(0,..). The macros are the SoC capability macros
 * (soc_caps.h), never a chip name.
 *
 * Error codes (negative errno, never a literal -1 / -2 in this header):
 *   -ENOTSUP   no DAC (S3/C3/C6), no PCNT (C3)
 *   -EINVAL    index / pin / mode / resolution / idle level impossible
 *   -EPERM     forbidden pin, or (I/O) not held / module dying
 *   -EBUSY     held by another module, or re-init with DIFFERENT parameters
 *   -ERANGE    PWM: combination impossible (freq x 2^res over the clock, no
 *              divider, real frequency > 1 % off) or duty > 2^res - 1
 *   -ENOSPC    PWM: the 3 timers carry other (freq, res) pairs; PCNT: no unit
 *   -ENODEV    PWM: duty on a channel that was stopped
 *   -EOVERFLOW PCNT: the counter wrapped since the last clear (value saturated)
 *   -EAGAIN    an internal lock was not obtained in its bound, or the driver-removal guard
 *   -EIO       any other driver failure */
#define ESPM_PWM_TIMERS     3          /* LEDC timers 1..3, timer 0 = camera */
#define ESPM_PWM_SRC_HZ     80000000u  /* APB (esp32/s3/c3) / PLL_F80M (c6): one source for every timer */
#define ESPM_PCNT_UNITS     4
#define ESPM_DAC_CHANNELS   2
#if CONFIG_IDF_TARGET_ESP32
  #define ESPM_PWM_CHANNELS  8
  #define ESPM_PWM_RES_MAX   20
#elif CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S2
  #define ESPM_PWM_CHANNELS  8
  #define ESPM_PWM_RES_MAX   14
#elif CONFIG_IDF_TARGET_ESP32C3
  #define ESPM_PWM_CHANNELS  6
  #define ESPM_PWM_RES_MAX   14
#elif CONFIG_IDF_TARGET_ESP32C6
  #define ESPM_PWM_CHANNELS  6
  #define ESPM_PWM_RES_MAX   20
#else
  #error "espm_hwguard.h: no LEDC table for this target, add one"
#endif
#if ESPM_PWM_CHANNELS > ESPM_BUS_INDEX_MAX || ESPM_PCNT_UNITS > ESPM_BUS_INDEX_MAX
  #error "ESPM_BUS_INDEX_MAX too small for the DAC / PWM / PCNT tables"
#endif

static inline int espm_dac_nchan(void)
{
#if SOC_DAC_SUPPORTED
    return ESPM_DAC_CHANNELS;
#else
    return 0;
#endif
}

/* GPIO of DAC channel `ch`, -1 if the chip has none. ESP32: 25/26, S2: 17/18. */
static inline int espm_dac_pin(int ch)
{
    if (ch < 0 || ch >= espm_dac_nchan()) return -1;
#if CONFIG_IDF_TARGET_ESP32S2
    return 17 + ch;
#else
    return 25 + ch;
#endif
}

static inline int espm_pcnt_nunits(void)
{
#if SOC_PCNT_SUPPORTED
    return ESPM_PCNT_UNITS;
#else
    return 0;
#endif
}

/* dac_init: capability, range, pin, THEN the claim. */
static inline int espm_hw_gate_dac_x(int channel, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (espm_dac_nchan() == 0) return -ENOTSUP;
    if (channel < 0 || channel >= espm_dac_nchan()) return -EINVAL;
    if (!espm_pin_allowed(espm_dac_pin(channel))) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_DAC, channel, fresh);
}

/* First line of dac_write: capability, range, possession. */
static inline int espm_hw_dac_check(int channel)
{
    if (espm_dac_nchan() == 0) return -ENOTSUP;
    if (channel < 0 || channel >= espm_dac_nchan()) return -EINVAL;
    return espm_hw_io_check(ESPM_BUS_DAC, channel);
}

/* pwm_init: arguments (-EINVAL), impossible combination (-ERANGE), pin filter
 * (-EPERM), THEN the claim. freq x 2^res is computed in 64 bits. */
static inline int espm_hw_gate_pwm_x(int channel, int pin, uint32_t freq_hz,
                                      uint8_t res_bits, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (channel < 0 || channel >= ESPM_PWM_CHANNELS) return -EINVAL;
    if (espm_hw_l3_pin_invalid(pin, true)) return -EINVAL;
    if (freq_hz == 0) return -EINVAL;
    if (res_bits < 1 || res_bits > ESPM_PWM_RES_MAX) return -EINVAL;
    if (((uint64_t)freq_hz << res_bits) > (uint64_t)ESPM_PWM_SRC_HZ) return -ERANGE;
    if (!espm_pin_allowed(pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_PWM, channel, fresh);
}

/* First line of pwm_set_duty / pwm_stop: range, then possession. */
static inline int espm_hw_pwm_check(int channel)
{
    if (channel < 0 || channel >= ESPM_PWM_CHANNELS) return -EINVAL;
    return espm_hw_io_check(ESPM_BUS_PWM, channel);
}

/* pcnt_init: capability, arguments, pin filter, THEN the claim. Mode 0 = single
 * edge counter on pin_a (pin_b must be -1), mode 1 = quadrature x4 (pin_b
 * mandatory, distinct from pin_a). Pins are inputs: no "output capable" test. */
static inline int espm_hw_gate_pcnt_x(int unit, int pin_a, int pin_b, int mode, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (espm_pcnt_nunits() == 0) return -ENOTSUP;
    if (unit < 0 || unit >= ESPM_PCNT_UNITS) return -EINVAL;
    if (mode != 0 && mode != 1) return -EINVAL;
    if (pin_a < 0 || pin_a >= GPIO_NUM_MAX) return -EINVAL;
    if (mode == 0) {
        if (pin_b != -1) return -EINVAL;
    } else {
        if (pin_b < 0 || pin_b >= GPIO_NUM_MAX || pin_b == pin_a) return -EINVAL;
    }
    if (!espm_pin_allowed(pin_a)) return -EPERM;
    if (mode == 1 && !espm_pin_allowed(pin_b)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_PCNT, unit, fresh);
}

/* First line of pcnt_get_count / pcnt_clear: capability, range, possession. */
static inline int espm_hw_pcnt_check(int unit)
{
    if (espm_pcnt_nunits() == 0) return -ENOTSUP;
    if (unit < 0 || unit >= ESPM_PCNT_UNITS) return -EINVAL;
    return espm_hw_io_check(ESPM_BUS_PCNT, unit);
}

/* ── 8. Slave roles + UART framing ──
 *
 * NO new bus type. A slave role claims the SAME (type, index) entry as the
 * master of that peripheral; the role is an attribute kept by each wrapper
 * (under its own per-bus lock), never a column of the generic bus table. A
 * successful teardown puts it back to ESPM_ROLE_MASTER (= "plain UART" too);
 * ESPM_ROLE_SLAVE also means "UART with an event queue".
 *
 * Error codes (negative errno, never a literal -1 / -2 in the slave code):
 *   -EINVAL    port / host / address / pin / frame parameter impossible (a pin of
 *              -1 included: no "keep the current pin" on I2C / SPI slave)
 *   -EPERM     forbidden pin, SPI host 0, or (I/O) not held / module dying
 *   -EBUSY     held by another module, bus open in the OTHER role, or
 *              re-init with DIFFERENT parameters
 *   -ENOTSUP   a valid call that THIS bus, in THIS mode, does not support
 *   -ENOENT    spi_slave_poll_result with nothing armed
 *   -EOVERFLOW spi_slave_poll_result: the master clocked MORE than was armed
 *   -EPROTO    spi_slave_poll_result: a frame cut inside a byte
 *   -ERANGE    uart_send_break: the estimated duration is over the 5 s bound
 *   -ETIMEDOUT the caller's delay elapsed with nothing to report
 *   -EAGAIN    an internal lock / buffer was not obtained in its bound (retry),
 *              or the driver-removal guard, or i2c_slave_set_response found no room
 *   -EIO       any other driver failure */
#define ESPM_ROLE_MASTER   0
#define ESPM_ROLE_SLAVE    1

/* Ports a module may open: the HIGH-PERFORMANCE ones (the C6 has SOC_I2C_NUM 2
 * and SOC_UART_NUM 3 but the extra one is LP, which the drivers refuse). */
#define ESPM_UART_BAUD_MAX  5000000u   /* per-chip ceiling not measured */

/* i2c_slave_init: arguments (-EINVAL), pin filter (-EPERM), THEN the claim. */
static inline int espm_hw_gate_i2c_slave_x(int port, int addr7, int sda_pin,
                                            int scl_pin, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (port < 0 || port >= ESPM_I2C_PORTS || port >= ESPM_BUS_INDEX_MAX) return -EINVAL;
    if (addr7 < 1 || addr7 > 0x7F) return -EINVAL;
    if (sda_pin < 0 || scl_pin < 0 || sda_pin == scl_pin) return -EINVAL;
    if (!espm_pin_allowed(sda_pin) || !espm_pin_allowed(scl_pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_I2C, port, fresh);
}

/* spi_slave_init: the hardware CS is mandatory on the slave side (it frames the
 * transaction), so every one of the four pins must exist and be distinct; MISO
 * is an output. Host 0 is the flash bus (-EPERM, as for the master). A host the
 * chip lacks (SPI3 on c3/c6) is refused by the driver (-EINVAL). */
static inline int espm_hw_gate_spi_slave_x(int host, int mosi_pin, int miso_pin,
                                            int sclk_pin, int cs_pin, uint8_t mode,
                                            bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (host < 0 || host >= ESPM_BUS_INDEX_MAX) return -EINVAL;
    if (mode > 3) return -EINVAL;
    if (mosi_pin < 0 || miso_pin < 0 || sclk_pin < 0 || cs_pin < 0) return -EINVAL;
    if (mosi_pin == miso_pin || mosi_pin == sclk_pin || mosi_pin == cs_pin ||
        miso_pin == sclk_pin || miso_pin == cs_pin || sclk_pin == cs_pin) return -EINVAL;
    if (!espm_pin_output_capable(miso_pin)) return -EINVAL;
    if (host == ESPM_SPI_HOST_FLASH) return -EPERM;
    if (!espm_pin_allowed(mosi_pin) || !espm_pin_allowed(miso_pin) ||
        !espm_pin_allowed(sclk_pin) || !espm_pin_allowed(cs_pin)) return -EPERM;
    return espm_registry_bus_claim(ESPM_BUS_SPI, host, fresh);
}

/* uart_init_ex: frame parameters (-EINVAL), then the console / pin filter and
 * the claim exactly as uart_init (-1 pin = keep the current one). parity: 0
 * none, 1 even, 2 odd. */
static inline int espm_hw_gate_uart_ex_x(int port, uint32_t baud, int tx_pin, int rx_pin,
                                          uint8_t data_bits, uint8_t parity,
                                          uint8_t stop_bits, bool *fresh)
{
    bool dummy; if (!fresh) fresh = &dummy;
    *fresh = false;
    if (port < 0 || port >= ESPM_UART_PORTS || port >= ESPM_BUS_INDEX_MAX) return -EINVAL;
    if (baud == 0 || baud > ESPM_UART_BAUD_MAX) return -EINVAL;
    if (data_bits < 5 || data_bits > 8) return -EINVAL;
    if (parity > 2) return -EINVAL;
    if (stop_bits != 1 && stop_bits != 2) return -EINVAL;
    return espm_hw_gate_uart_x(port, tx_pin, rx_pin, fresh);
}

#endif /* ESPM_HWGUARD_H */
