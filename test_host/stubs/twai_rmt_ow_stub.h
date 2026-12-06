/* SPDX-License-Identifier: MIT */
/* Host fakes for the ESP-IDF TWAI + RMT + gpio + timer API, just enough for the
 * TWAI-CORE / RMT-CORE / OW-CORE blocks of src/espm_syscall.c. Declarations
 * mirror the IDF (driver/twai.h, driver/rmt_*.h) for the members the blocks
 * use. The fake drivers live in test_twai_rmt_ow.h. */
#pragma once
#include "adc_stub.h"      /* esp_err_t, ESP_ERR_*, spi_stub.h */
#ifndef ESP_ERR_NOT_FOUND
#define ESP_ERR_NOT_FOUND 0x105
#endif
#ifndef MALLOC_CAP_INTERNAL
#define MALLOC_CAP_INTERNAL 0x800
#define MALLOC_CAP_8BIT     0x4
#endif
typedef int gpio_num_t;
int gpio_get_level(gpio_num_t pin);
int64_t esp_timer_get_time(void);

/* ---- TWAI (values of twai_state_t as in twai_types.h) ---- */
typedef struct twai_obj_t *twai_handle_t;
typedef enum { TWAI_STATE_STOPPED, TWAI_STATE_RUNNING, TWAI_STATE_BUS_OFF, TWAI_STATE_RECOVERING } twai_state_t;
typedef enum { TWAI_MODE_NORMAL, TWAI_MODE_NO_ACK, TWAI_MODE_LISTEN_ONLY } twai_mode_t;
typedef struct {
    int controller_id; twai_mode_t mode; gpio_num_t tx_io, rx_io, clkout_io, bus_off_io;
    uint32_t tx_queue_len, rx_queue_len, alerts_enabled, clkout_divider; int intr_flags;
} twai_general_config_t;
typedef struct { int clk_src; uint32_t quanta_resolution_hz; uint32_t brp; uint8_t tseg_1, tseg_2, sjw; bool triple_sampling; } twai_timing_config_t;
typedef struct { uint32_t acceptance_code, acceptance_mask; bool single_filter; } twai_filter_config_t;
typedef struct {
    union { struct { uint32_t extd: 1; uint32_t rtr: 1; uint32_t ss: 1; uint32_t self: 1; uint32_t dlc_non_comp: 1; uint32_t reserved: 27; }; uint32_t flags; };
    uint32_t identifier; uint8_t data_length_code; uint8_t data[8];
} twai_message_t;
typedef struct {
    twai_state_t state; uint32_t msgs_to_tx, msgs_to_rx, tx_error_counter, rx_error_counter,
    tx_failed_count, rx_missed_count, rx_overrun_count, arb_lost_count, bus_error_count;
} twai_status_info_t;
#define TWAI_MODE_NORMAL_ TWAI_MODE_NORMAL
#define TWAI_GENERAL_CONFIG_DEFAULT_V2(c, tx, rx, m) {.controller_id = (c), .mode = (m), .tx_io = (tx), .rx_io = (rx), \
    .clkout_io = -1, .bus_off_io = -1, .tx_queue_len = 5, .rx_queue_len = 5, .alerts_enabled = 0, .clkout_divider = 0, .intr_flags = 1}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() {.acceptance_code = 0, .acceptance_mask = 0xFFFFFFFF, .single_filter = true}
/* Presets exist under the same conditions as hal/twai_types.h: the slow ones
 * need SOC_TWAI_BRP_MAX > 256 (not the classic ESP32). quanta_resolution_hz
 * carries the bitrate so a test can see WHICH preset was picked. The two
 * ESP32-classic-only gaps are what -ENOTSUP is for. */
#if !CONFIG_IDF_TARGET_ESP32
#define TWAI_TIMING_CONFIG_1KBITS()    {.quanta_resolution_hz = 1000}
#define TWAI_TIMING_CONFIG_5KBITS()    {.quanta_resolution_hz = 5000}
#define TWAI_TIMING_CONFIG_10KBITS()   {.quanta_resolution_hz = 10000}
#define TWAI_TIMING_CONFIG_12_5KBITS() {.quanta_resolution_hz = 12500}
#define TWAI_TIMING_CONFIG_16KBITS()   {.quanta_resolution_hz = 16000}
#define TWAI_TIMING_CONFIG_20KBITS()   {.quanta_resolution_hz = 20000}
#endif
#define TWAI_TIMING_CONFIG_25KBITS()   {.quanta_resolution_hz = 25000}
#define TWAI_TIMING_CONFIG_50KBITS()   {.quanta_resolution_hz = 50000}
#define TWAI_TIMING_CONFIG_100KBITS()  {.quanta_resolution_hz = 100000}
#define TWAI_TIMING_CONFIG_125KBITS()  {.quanta_resolution_hz = 125000}
#define TWAI_TIMING_CONFIG_250KBITS()  {.quanta_resolution_hz = 250000}
#define TWAI_TIMING_CONFIG_500KBITS()  {.quanta_resolution_hz = 500000}
#define TWAI_TIMING_CONFIG_800KBITS()  {.quanta_resolution_hz = 800000}
#define TWAI_TIMING_CONFIG_1MBITS()    {.quanta_resolution_hz = 1000000}
esp_err_t twai_driver_install_v2(const twai_general_config_t *g, const twai_timing_config_t *t, const twai_filter_config_t *f, twai_handle_t *h);
esp_err_t twai_driver_uninstall_v2(twai_handle_t h);
esp_err_t twai_start_v2(twai_handle_t h);
esp_err_t twai_stop_v2(twai_handle_t h);
esp_err_t twai_transmit_v2(twai_handle_t h, const twai_message_t *m, TickType_t t);
esp_err_t twai_receive_v2(twai_handle_t h, twai_message_t *m, TickType_t t);
esp_err_t twai_initiate_recovery_v2(twai_handle_t h);
esp_err_t twai_get_status_info_v2(twai_handle_t h, twai_status_info_t *s);

/* ---- RMT ---- */
#define SOC_RMT_MEM_WORDS_PER_CHANNEL 48
#define RMT_CLK_SRC_DEFAULT 0
typedef struct rmt_channel_t *rmt_channel_handle_t;
typedef struct rmt_encoder_t *rmt_encoder_handle_t;
typedef struct { uint32_t num_symbols; } rmt_tx_done_event_data_t_unused;
typedef struct { uint32_t *received_symbols; size_t num_symbols; struct { uint32_t is_last: 1; } flags; } rmt_rx_done_event_data_t;
typedef bool (*rmt_rx_done_callback_t)(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *e, void *ctx);
typedef struct { rmt_rx_done_callback_t on_recv_done; } rmt_rx_event_callbacks_t;
typedef struct { gpio_num_t gpio_num; int clk_src; uint32_t resolution_hz; size_t mem_block_symbols; size_t trans_queue_depth; int intr_priority;
    struct { uint32_t invert_out: 1; uint32_t with_dma: 1; uint32_t io_loop_back: 1; uint32_t io_od_mode: 1; } flags; } rmt_tx_channel_config_t;
typedef struct { gpio_num_t gpio_num; int clk_src; uint32_t resolution_hz; size_t mem_block_symbols; int intr_priority;
    struct { uint32_t invert_in: 1; uint32_t with_dma: 1; uint32_t io_loop_back: 1; } flags; } rmt_rx_channel_config_t;
typedef struct { int loop_count; struct { uint32_t eot_level: 1; uint32_t queue_nonblocking: 1; } flags; } rmt_transmit_config_t;
typedef struct { uint32_t signal_range_min_ns, signal_range_max_ns; struct { uint32_t en_partial_rx: 1; } flags; } rmt_receive_config_t;
typedef struct { int unused; } rmt_copy_encoder_config_t;
esp_err_t rmt_new_tx_channel(const rmt_tx_channel_config_t *c, rmt_channel_handle_t *h);
esp_err_t rmt_new_rx_channel(const rmt_rx_channel_config_t *c, rmt_channel_handle_t *h);
esp_err_t rmt_new_copy_encoder(const rmt_copy_encoder_config_t *c, rmt_encoder_handle_t *e);
esp_err_t rmt_del_encoder(rmt_encoder_handle_t e);
esp_err_t rmt_del_channel(rmt_channel_handle_t h);
esp_err_t rmt_enable(rmt_channel_handle_t h);
esp_err_t rmt_disable(rmt_channel_handle_t h);
esp_err_t rmt_transmit(rmt_channel_handle_t h, rmt_encoder_handle_t e, const void *p, size_t n, const rmt_transmit_config_t *c);
esp_err_t rmt_tx_wait_all_done(rmt_channel_handle_t h, int ms);
esp_err_t rmt_receive(rmt_channel_handle_t h, void *buf, size_t n, const rmt_receive_config_t *c);
esp_err_t rmt_rx_register_event_callbacks(rmt_channel_handle_t h, const rmt_rx_event_callbacks_t *cbs, void *ud);
