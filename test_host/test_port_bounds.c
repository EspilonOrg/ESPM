/* SPDX-License-Identifier: MIT */
/*
 * Host test of the gates of src/espm_hwguard.h that depend on the chip and on the firmware's own pins: the port bound of the master
 * UART/I2C gates, the pins the firmware drives (console, modem), the ESP32 in-package pins, the RMT limits, the C3 ADC2 table.
 * Built once per target by run.sh with that target's -D set. The registry is replaced by a gate that grants every claim.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include "../src/espm_hwguard.h"

int espm_registry_bus_claim(int type, int index, bool *fresh) { (void)type; (void)index; if (fresh) *fresh = true; return 0; }
int espm_bus_driver_delete(int type, int index) { (void)type; (void)index; return 0; }
bool espm_registry_bus_held(int type, int index) { (void)type; (void)index; return true; }
void espm_registry_bus_release(int type, int index) { (void)type; (void)index; }

static int g_fail;
#define CHECK(name, cond) do { if (cond) printf("  ok   %s\n", name); else { printf("  FAIL %s\n", name); g_fail++; } } while (0)

int main(void)
{
    printf("[port-bounds] target %s\n", TARGET_NAME);
    /* K-9 */
    CHECK("uart_init: the first port past the high-power UARTs -> -EINVAL", espm_hw_gate_uart(X_UART_N, -1, -1) == -EINVAL);
    CHECK("uart_init: the last high-power UART is claimable", espm_hw_gate_uart(X_UART_N - 1, -1, -1) == 0);
    CHECK("i2c_init: the first port past the high-power I2C -> -EINVAL", espm_hw_gate_i2c(X_I2C_N, 18, 19) == -EINVAL);
    CHECK("i2c_init: the last high-power I2C is claimable", espm_hw_gate_i2c(X_I2C_N - 1, 18, 19) == 0);
    /* K-1 / K-8 */
    bool f;
    CHECK("RMT TX: 80 MHz / 256 is the floor", espm_hw_gate_rmt_tx_x(0, 18, 312499, &f) == -EINVAL && espm_hw_gate_rmt_tx_x(0, 18, 312500, &f) == 0);
    CHECK("RMT TX: 100 kHz needs a divider of 800, refused", espm_hw_gate_rmt_tx_x(0, 18, 100000, &f) == -EINVAL);
    CHECK("RMT RX: 80 MHz / 256 is the floor", espm_hw_gate_rmt_rx_x(0, 18, 312499, 100, 100000, &f) == -EINVAL);
    CHECK("RMT RX: filter of 3187 ns accepted, 3188 ns refused (255 filter cycles)",
          espm_hw_gate_rmt_rx_x(0, 18, 1000000, 3187, 100000, &f) == 0 && espm_hw_gate_rmt_rx_x(0, 18, 1000000, 3188, 100000, &f) == -EINVAL);
#ifdef X_C3
    CHECK("C3: ADC2 has no channel (adc_oneshot refuses it)", espm_adc_nchan(2) == 0 && espm_hw_gate_adc_x(2, 0, 0, &f) == -EINVAL);
#endif
#ifdef X_FW_PINS
    /* Y-8 / K-3: pins and port the firmware owns */
    CHECK("console TX pin refused", !espm_pin_allowed(ESPM_CONSOLE_TX_PIN) && espm_hw_gate_i2c(0, ESPM_CONSOLE_TX_PIN, 5) == -EPERM);
    CHECK("console RX pin refused for uart_init", espm_hw_gate_uart(1, 4, ESPM_CONSOLE_RX_PIN) == -EPERM);
    CHECK("modem pins refused",
          !espm_pin_allowed(ESPM_MODEM_PIN_A) && !espm_pin_allowed(ESPM_MODEM_PIN_B) && !espm_pin_allowed(ESPM_MODEM_PIN_C) &&
          !espm_pin_allowed(ESPM_MODEM_PIN_D) && !espm_pin_allowed(ESPM_MODEM_PIN_E));
    CHECK("modem UART port refused: the live PPP link is not reconfigured", espm_hw_gate_uart(ESPM_MODEM_UART_NUM, -1, -1) == -EPERM);
    CHECK("a pin the firmware does not use stays allowed", espm_pin_allowed(4) || ESPM_MODEM_PIN_C == 4 || ESPM_CONSOLE_TX_PIN == 4);
#endif
#ifdef X_ESP32
    extern uint32_t g_espm_pkg_ver_host;
    g_espm_pkg_ver_host = 0;
    CHECK("D0WD: GPIO16/17/18 are usable (no PSRAM)", espm_pin_allowed(16) && espm_pin_allowed(17) && espm_pin_allowed(18));
    g_espm_pkg_ver_host = 5;
    CHECK("PICO-D4: GPIO16/17 refused without CONFIG_SPIRAM", !espm_pin_allowed(16) && !espm_pin_allowed(17) && espm_pin_allowed(18));
    g_espm_pkg_ver_host = 6;
    CHECK("PICO-V3-02: GPIO16/17/18 refused", !espm_pin_allowed(16) && !espm_pin_allowed(17) && !espm_pin_allowed(18));
    g_espm_pkg_ver_host = 0;
#endif
    printf("[port-bounds] %s\n", g_fail ? "FAILED" : "all ok");
    return g_fail ? 1 : 0;
}
