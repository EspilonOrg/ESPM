/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Espilon Syscall & Payload Manager
 * Default syscalls: every slot an integration may leave unwired starts as a refusal.
 *
 * A slot left NULL is a jump to address 0 in the module, indistinguishable from
 * a working one at compile time. Each slot listed here points at a function that
 * returns -ENOSYS instead. espm_syscall_init() installs these first and the real
 * wrappers overwrite the slots they implement; a host firmware that has USB
 * support overwrites the USB slots with its own driver.
 *
 * Covered: the 43 slots at the end of espm_sys_t (SPI, UART, I2C, ADC, TWAI, RMT,
 * 1-Wire, slave roles, UART framing, DAC, PWM, PCNT, GPIO group) and the 20 USB
 * slots this component does not wire itself (usb_dev_*, usb_hid_*, usb_msc_*,
 * usb_cdc_*, usb_net_*, usb_query_liveness and the two MSC streaming slots).
 * gpio_set_mask and gpio_get_mask have no implementation in this release and
 * keep this refusal. A slot appended to espm_sys_t later gets its default here.
 *
 * No ESP-IDF dependency on purpose: test_host/ builds this file as is.
 */
#include <errno.h>
#include "espm_module.h"
#include "espm_syscall_defaults.h"

/* ── SPI master, UART write with timeout, I2C combined transfer ── */

static int default_spi_init(int host, int mosi_pin, int miso_pin, int sclk_pin, uint32_t clock_hz, uint8_t mode)
{
    (void)host; (void)mosi_pin; (void)miso_pin; (void)sclk_pin; (void)clock_hz; (void)mode;
    return -ENOSYS;
}

static int default_spi_transfer(int host, int cs_pin, const void *tx, void *rx, size_t len, uint32_t timeout_ms)
{
    (void)host; (void)cs_pin; (void)tx; (void)rx; (void)len; (void)timeout_ms;
    return -ENOSYS;
}

static int default_uart_write_timeout(int port, const void *data, size_t len, uint32_t timeout_ms)
{
    (void)port; (void)data; (void)len; (void)timeout_ms;
    return -ENOSYS;
}

static int default_i2c_xfer(int port, uint8_t addr, const void *wbuf, size_t wlen, void *rbuf, size_t rlen, uint32_t timeout_ms)
{
    (void)port; (void)addr; (void)wbuf; (void)wlen; (void)rbuf; (void)rlen; (void)timeout_ms;
    return -ENOSYS;
}

/* ── ADC ── */

static int default_adc_init(int unit, int channel, int atten)
{
    (void)unit; (void)channel; (void)atten;
    return -ENOSYS;
}

static int default_adc_read_raw(int unit, int channel)
{
    (void)unit; (void)channel;
    return -ENOSYS;
}

static int default_adc_read_mv(int unit, int channel)
{
    (void)unit; (void)channel;
    return -ENOSYS;
}

/* ── TWAI / CAN ── */

static int default_twai_init(int controller, int tx_pin, int rx_pin, uint32_t bitrate_bps)
{
    (void)controller; (void)tx_pin; (void)rx_pin; (void)bitrate_bps;
    return -ENOSYS;
}

static int default_twai_send(int controller, uint32_t id, const void *data, size_t len, bool extended, bool rtr, uint32_t timeout_ms)
{
    (void)controller; (void)id; (void)data; (void)len; (void)extended; (void)rtr; (void)timeout_ms;
    return -ENOSYS;
}

static int default_twai_recv(int controller, uint32_t *out_id, void *out_data, size_t *out_len, bool *out_extended, bool *out_rtr, uint32_t timeout_ms)
{
    (void)controller; (void)out_id; (void)out_data; (void)out_len; (void)out_extended; (void)out_rtr; (void)timeout_ms;
    return -ENOSYS;
}

static int default_twai_get_status(int controller, int *out_state, uint32_t *out_tx_err_count, uint32_t *out_rx_err_count)
{
    (void)controller; (void)out_state; (void)out_tx_err_count; (void)out_rx_err_count;
    return -ENOSYS;
}

static int default_twai_recover(int controller)
{
    (void)controller;
    return -ENOSYS;
}

/* ── RMT ── */

static int default_rmt_tx_init(int channel, int gpio_pin, uint32_t resolution_hz)
{
    (void)channel; (void)gpio_pin; (void)resolution_hz;
    return -ENOSYS;
}

static int default_rmt_tx_symbols(int channel, const espm_rmt_symbol_t *symbols, size_t count, uint32_t timeout_ms)
{
    (void)channel; (void)symbols; (void)count; (void)timeout_ms;
    return -ENOSYS;
}

static int default_rmt_rx_init(int channel, int gpio_pin, uint32_t resolution_hz, uint32_t min_ns, uint32_t max_ns)
{
    (void)channel; (void)gpio_pin; (void)resolution_hz; (void)min_ns; (void)max_ns;
    return -ENOSYS;
}

static int default_rmt_rx_symbols(int channel, espm_rmt_symbol_t *out_symbols, size_t *inout_count, uint32_t timeout_ms)
{
    (void)channel; (void)out_symbols; (void)inout_count; (void)timeout_ms;
    return -ENOSYS;
}

/* ── 1-Wire ── */

static int default_onewire_init(int line, int gpio_pin)
{
    (void)line; (void)gpio_pin;
    return -ENOSYS;
}

static int default_onewire_reset(int line)
{
    (void)line;
    return -ENOSYS;
}

static int default_onewire_write_byte(int line, uint8_t byte)
{
    (void)line; (void)byte;
    return -ENOSYS;
}

static int default_onewire_read_byte(int line)
{
    (void)line;
    return -ENOSYS;
}

static int default_onewire_search_rom(int line, uint8_t *out_roms, size_t max_roms)
{
    (void)line; (void)out_roms; (void)max_roms;
    return -ENOSYS;
}

/* ── I2C slave, SPI slave, UART framing ── */

static int default_i2c_slave_init(int port, uint8_t addr7, int sda_pin, int scl_pin)
{
    (void)port; (void)addr7; (void)sda_pin; (void)scl_pin;
    return -ENOSYS;
}

static int default_i2c_slave_set_response(int port, const void *data, size_t len)
{
    (void)port; (void)data; (void)len;
    return -ENOSYS;
}

static int default_i2c_slave_poll_write(int port, void *buf, size_t max, uint32_t timeout_ms)
{
    (void)port; (void)buf; (void)max; (void)timeout_ms;
    return -ENOSYS;
}

static int default_spi_slave_init(int host, int mosi_pin, int miso_pin, int sclk_pin, int cs_pin, uint8_t mode)
{
    (void)host; (void)mosi_pin; (void)miso_pin; (void)sclk_pin; (void)cs_pin; (void)mode;
    return -ENOSYS;
}

static int default_spi_slave_arm(int host, const void *tx, size_t tx_len, size_t rx_capacity)
{
    (void)host; (void)tx; (void)tx_len; (void)rx_capacity;
    return -ENOSYS;
}

static int default_spi_slave_poll_result(int host, void *rx_buf, size_t rx_max, size_t *out_len, uint32_t timeout_ms)
{
    (void)host; (void)rx_buf; (void)rx_max; (void)out_len; (void)timeout_ms;
    return -ENOSYS;
}

static int default_uart_init_ex(int port, uint32_t baud, int tx_pin, int rx_pin, uint8_t data_bits, uint8_t parity, uint8_t stop_bits)
{
    (void)port; (void)baud; (void)tx_pin; (void)rx_pin; (void)data_bits; (void)parity; (void)stop_bits;
    return -ENOSYS;
}

static int default_uart_send_break(int port, const void *data, size_t len, int break_bits)
{
    (void)port; (void)data; (void)len; (void)break_bits;
    return -ENOSYS;
}

static int default_uart_poll_event(int port, uint8_t *evt_type, uint32_t timeout_ms)
{
    (void)port; (void)evt_type; (void)timeout_ms;
    return -ENOSYS;
}

/* ── DAC, PWM, pulse counter ── */

static int default_dac_init(int channel)
{
    (void)channel;
    return -ENOSYS;
}

static int default_dac_write(int channel, uint8_t value)
{
    (void)channel; (void)value;
    return -ENOSYS;
}

static int default_pwm_init(int channel, int pin, uint32_t freq_hz, uint8_t resolution_bits)
{
    (void)channel; (void)pin; (void)freq_hz; (void)resolution_bits;
    return -ENOSYS;
}

static int default_pwm_set_duty(int channel, uint32_t duty)
{
    (void)channel; (void)duty;
    return -ENOSYS;
}

static int default_pwm_stop(int channel, int idle_level)
{
    (void)channel; (void)idle_level;
    return -ENOSYS;
}

static int default_pcnt_init(int unit, int pin_a, int pin_b, int mode)
{
    (void)unit; (void)pin_a; (void)pin_b; (void)mode;
    return -ENOSYS;
}

static int default_pcnt_get_count(int unit, int16_t *out_count)
{
    (void)unit; (void)out_count;
    return -ENOSYS;
}

static int default_pcnt_clear(int unit)
{
    (void)unit;
    return -ENOSYS;
}

/* ── GPIO group: no implementation in this release, the refusal is the behaviour ── */

static int default_gpio_set_mask(uint64_t mask, uint64_t values)
{
    (void)mask; (void)values;
    return -ENOSYS;
}

static int default_gpio_get_mask(uint64_t mask, uint64_t *out_values)
{
    (void)mask; (void)out_values;
    return -ENOSYS;
}

/* ── Encrypted tunnel: the firmware provides these, the refusal is the default ── */

static int default_tun_begin(const uint8_t *dev_nonce, const uint8_t *srv_nonce)
{
    (void)dev_nonce; (void)srv_nonce;
    return -ENOSYS;
}

static int default_tun_seal(const void *plain, size_t plain_len, void *out, size_t out_cap)
{
    (void)plain; (void)plain_len; (void)out; (void)out_cap;
    return -ENOSYS;
}

static int default_tun_open(const void *in, size_t in_len, void *out, size_t out_cap)
{
    (void)in; (void)in_len; (void)out; (void)out_cap;
    return -ENOSYS;
}

/* ── USB device: the 20 slots this component leaves to the host firmware ── */

static int default_usb_dev_config(const espm_usb_desc_t *desc, uint32_t classes)
{
    (void)desc; (void)classes;
    return -ENOSYS;
}

static int default_usb_dev_start(void)
{
    return -ENOSYS;
}

static int default_usb_dev_stop(void)
{
    return -ENOSYS;
}

static int default_usb_dev_mounted(void)
{
    return -ENOSYS;
}

static int default_usb_dev_poll_event(espm_usb_evt_t *out, uint32_t timeout_ms)
{
    (void)out; (void)timeout_ms;
    return -ENOSYS;
}

static int default_usb_hid_add(const espm_usb_hid_report_desc_t *report_desc)
{
    (void)report_desc;
    return -ENOSYS;
}

static int default_usb_hid_ready(void)
{
    return -ENOSYS;
}

static int default_usb_hid_send(uint8_t report_id, const void *data, size_t len)
{
    (void)report_id; (void)data; (void)len;
    return -ENOSYS;
}

static int default_usb_hid_poll_output(uint8_t *rid, void *buf, size_t max, uint32_t timeout_ms)
{
    (void)rid; (void)buf; (void)max; (void)timeout_ms;
    return -ENOSYS;
}

static int default_usb_msc_add(uint32_t block_count, uint16_t block_size)
{
    (void)block_count; (void)block_size;
    return -ENOSYS;
}

static int default_usb_msc_set_block(uint32_t lba, const void *data, uint16_t len)
{
    (void)lba; (void)data; (void)len;
    return -ENOSYS;
}

static int default_usb_cdc_add(void)
{
    return -ENOSYS;
}

static int default_usb_cdc_write(const void *data, size_t len)
{
    (void)data; (void)len;
    return -ENOSYS;
}

static int default_usb_cdc_read(void *buf, size_t max, uint32_t timeout_ms)
{
    (void)buf; (void)max; (void)timeout_ms;
    return -ENOSYS;
}

static int default_usb_net_add(const uint8_t mac[6])
{
    (void)mac;
    return -ENOSYS;
}

static int default_usb_net_rx(void *frame, size_t max, uint32_t timeout_ms)
{
    (void)frame; (void)max; (void)timeout_ms;
    return -ENOSYS;
}

static int default_usb_net_tx(const void *frame, size_t len)
{
    (void)frame; (void)len;
    return -ENOSYS;
}

static int default_usb_query_liveness(espm_usb_liveness_t *out)
{
    (void)out;
    return -ENOSYS;
}

static int default_usb_msc_get_pending_read(uint32_t *out_lba_list, uint16_t *out_count, uint16_t max_count)
{
    (void)out_lba_list; (void)out_count; (void)max_count;
    return -ENOSYS;
}

static int default_usb_msc_wait_block_ready(uint32_t timeout_ms)
{
    (void)timeout_ms;
    return -ENOSYS;
}

void espm_syscall_defaults_install(espm_sys_t *sys)
{
    /* the 43 slots at the end of the table */
    sys->spi_init                 = default_spi_init;
    sys->spi_transfer             = default_spi_transfer;
    sys->uart_write_timeout       = default_uart_write_timeout;
    sys->i2c_xfer                 = default_i2c_xfer;
    sys->adc_init                 = default_adc_init;
    sys->adc_read_raw             = default_adc_read_raw;
    sys->adc_read_mv              = default_adc_read_mv;
    sys->twai_init                = default_twai_init;
    sys->twai_send                = default_twai_send;
    sys->twai_recv                = default_twai_recv;
    sys->twai_get_status          = default_twai_get_status;
    sys->twai_recover             = default_twai_recover;
    sys->rmt_tx_init              = default_rmt_tx_init;
    sys->rmt_tx_symbols           = default_rmt_tx_symbols;
    sys->rmt_rx_init              = default_rmt_rx_init;
    sys->rmt_rx_symbols           = default_rmt_rx_symbols;
    sys->onewire_init             = default_onewire_init;
    sys->onewire_reset            = default_onewire_reset;
    sys->onewire_write_byte       = default_onewire_write_byte;
    sys->onewire_read_byte        = default_onewire_read_byte;
    sys->onewire_search_rom       = default_onewire_search_rom;
    sys->i2c_slave_init           = default_i2c_slave_init;
    sys->i2c_slave_set_response   = default_i2c_slave_set_response;
    sys->i2c_slave_poll_write     = default_i2c_slave_poll_write;
    sys->spi_slave_init           = default_spi_slave_init;
    sys->spi_slave_arm            = default_spi_slave_arm;
    sys->spi_slave_poll_result    = default_spi_slave_poll_result;
    sys->uart_init_ex             = default_uart_init_ex;
    sys->uart_send_break          = default_uart_send_break;
    sys->uart_poll_event          = default_uart_poll_event;
    sys->dac_init                 = default_dac_init;
    sys->dac_write                = default_dac_write;
    sys->pwm_init                 = default_pwm_init;
    sys->pwm_set_duty             = default_pwm_set_duty;
    sys->pwm_stop                 = default_pwm_stop;
    sys->pcnt_init                = default_pcnt_init;
    sys->pcnt_get_count           = default_pcnt_get_count;
    sys->pcnt_clear               = default_pcnt_clear;
    sys->gpio_set_mask            = default_gpio_set_mask;
    sys->gpio_get_mask            = default_gpio_get_mask;
    sys->tun_begin                = default_tun_begin;
    sys->tun_seal                 = default_tun_seal;
    sys->tun_open                 = default_tun_open;

    /* the 20 USB slots a host without USB support would otherwise leave NULL */
    sys->usb_dev_config           = default_usb_dev_config;
    sys->usb_dev_start            = default_usb_dev_start;
    sys->usb_dev_stop             = default_usb_dev_stop;
    sys->usb_dev_mounted          = default_usb_dev_mounted;
    sys->usb_dev_poll_event       = default_usb_dev_poll_event;
    sys->usb_hid_add              = default_usb_hid_add;
    sys->usb_hid_ready            = default_usb_hid_ready;
    sys->usb_hid_send             = default_usb_hid_send;
    sys->usb_hid_poll_output      = default_usb_hid_poll_output;
    sys->usb_msc_add              = default_usb_msc_add;
    sys->usb_msc_set_block        = default_usb_msc_set_block;
    sys->usb_cdc_add              = default_usb_cdc_add;
    sys->usb_cdc_write            = default_usb_cdc_write;
    sys->usb_cdc_read             = default_usb_cdc_read;
    sys->usb_net_add              = default_usb_net_add;
    sys->usb_net_rx               = default_usb_net_rx;
    sys->usb_net_tx               = default_usb_net_tx;
    sys->usb_query_liveness       = default_usb_query_liveness;
    sys->usb_msc_get_pending_read = default_usb_msc_get_pending_read;
    sys->usb_msc_wait_block_ready = default_usb_msc_wait_block_ready;
}
