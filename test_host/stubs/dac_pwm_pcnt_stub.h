/* SPDX-License-Identifier: MIT */
/* Host fakes for the ESP-IDF DAC oneshot + LEDC + PCNT API, just enough for the
 * DAC-CORE / PWM-CORE / PCNT-CORE blocks of src/espm_syscall.c. Declarations
 * mirror the IDF (driver/dac_oneshot.h, driver/ledc.h, driver/pulse_cnt.h) for
 * the members the blocks use. The fake drivers live in test_dac_pwm_pcnt.h.
 * Capability macros (SOC_DAC_SUPPORTED, SOC_PCNT_SUPPORTED, SOC_LEDC_*) come
 * from run.sh, per target, exactly like soc_caps.h does in the real build. */
#pragma once
#include "twai_rmt_ow_stub.h"      /* esp_err_t, ESP_ERR_*, gpio_num_t */

/* ---- DAC (declared always, DEFINED by the fake only when SOC_DAC_SUPPORTED) ---- */
typedef int dac_channel_t;
typedef struct dac_oneshot_s *dac_oneshot_handle_t;
typedef struct { dac_channel_t chan_id; } dac_oneshot_config_t;
esp_err_t dac_oneshot_new_channel(const dac_oneshot_config_t *c, dac_oneshot_handle_t *h);
esp_err_t dac_oneshot_del_channel(dac_oneshot_handle_t h);
esp_err_t dac_oneshot_output_voltage(dac_oneshot_handle_t h, uint8_t v);

/* ---- LEDC ---- */
typedef enum { LEDC_HIGH_SPEED_MODE = 0, LEDC_LOW_SPEED_MODE, LEDC_SPEED_MODE_MAX } ledc_mode_t;
typedef enum { LEDC_TIMER_0 = 0, LEDC_TIMER_1, LEDC_TIMER_2, LEDC_TIMER_3, LEDC_TIMER_MAX } ledc_timer_t;
typedef enum { LEDC_CHANNEL_0 = 0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3, LEDC_CHANNEL_4,
               LEDC_CHANNEL_5, LEDC_CHANNEL_6, LEDC_CHANNEL_7, LEDC_CHANNEL_MAX } ledc_channel_t;
typedef int ledc_timer_bit_t;
typedef enum { LEDC_AUTO_CLK = 0, LEDC_USE_APB_CLK = 1, LEDC_USE_PLL_DIV_CLK = 2 } ledc_clk_cfg_t;
typedef enum { LEDC_INTR_DISABLE = 0, LEDC_INTR_FADE_END } ledc_intr_type_t;
typedef struct {
    int gpio_num; ledc_mode_t speed_mode; ledc_channel_t channel; ledc_intr_type_t intr_type;
    ledc_timer_t timer_sel; uint32_t duty; int hpoint; struct { unsigned int output_invert: 1; } flags;
} ledc_channel_config_t;
typedef struct {
    ledc_mode_t speed_mode; ledc_timer_bit_t duty_resolution; ledc_timer_t timer_num;
    uint32_t freq_hz; ledc_clk_cfg_t clk_cfg; bool deconfigure;
} ledc_timer_config_t;
esp_err_t ledc_channel_config(const ledc_channel_config_t *c);
esp_err_t ledc_timer_config(const ledc_timer_config_t *c);
esp_err_t ledc_timer_pause(ledc_mode_t m, ledc_timer_t t);
esp_err_t ledc_set_duty(ledc_mode_t m, ledc_channel_t ch, uint32_t duty);
esp_err_t ledc_update_duty(ledc_mode_t m, ledc_channel_t ch);
esp_err_t ledc_stop(ledc_mode_t m, ledc_channel_t ch, uint32_t idle);
uint32_t  ledc_get_freq(ledc_mode_t m, ledc_timer_t t);
esp_err_t gpio_reset_pin(gpio_num_t pin);

/* ---- PCNT ---- */
typedef struct pcnt_unit_t *pcnt_unit_handle_t;
typedef struct pcnt_chan_t *pcnt_channel_handle_t;
typedef enum { PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_HOLD } pcnt_channel_level_action_t;
typedef enum { PCNT_CHANNEL_EDGE_ACTION_HOLD, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE } pcnt_channel_edge_action_t;
typedef struct { int watch_point_value; int zero_cross_mode; } pcnt_watch_event_data_t;
typedef bool (*pcnt_watch_cb_t)(pcnt_unit_handle_t unit, const pcnt_watch_event_data_t *edata, void *user_ctx);
typedef struct { pcnt_watch_cb_t on_reach; } pcnt_event_callbacks_t;
typedef struct { int low_limit, high_limit, intr_priority; struct { uint32_t accum_count: 1; } flags; } pcnt_unit_config_t;
typedef struct { int edge_gpio_num, level_gpio_num;
    struct { uint32_t invert_edge_input: 1, invert_level_input: 1, virt_edge_io_level: 1, virt_level_io_level: 1, io_loop_back: 1; } flags; } pcnt_chan_config_t;
esp_err_t pcnt_new_unit(const pcnt_unit_config_t *c, pcnt_unit_handle_t *u);
esp_err_t pcnt_del_unit(pcnt_unit_handle_t u);
esp_err_t pcnt_unit_enable(pcnt_unit_handle_t u);
esp_err_t pcnt_unit_disable(pcnt_unit_handle_t u);
esp_err_t pcnt_unit_start(pcnt_unit_handle_t u);
esp_err_t pcnt_unit_stop(pcnt_unit_handle_t u);
esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t u);
esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t u, int *v);
esp_err_t pcnt_unit_register_event_callbacks(pcnt_unit_handle_t u, const pcnt_event_callbacks_t *c, void *ud);
esp_err_t pcnt_unit_add_watch_point(pcnt_unit_handle_t u, int wp);
esp_err_t pcnt_new_channel(pcnt_unit_handle_t u, const pcnt_chan_config_t *c, pcnt_channel_handle_t *ch);
esp_err_t pcnt_del_channel(pcnt_channel_handle_t ch);
esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t ch, pcnt_channel_edge_action_t pos, pcnt_channel_edge_action_t neg);
esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t ch, pcnt_channel_level_action_t high, pcnt_channel_level_action_t low);
