/* SPDX-License-Identifier: MIT */
/* Host fakes for the ESP-IDF ADC oneshot + calibration API, just enough for
 * the ADC block of src/espm_syscall.c (extracted between ADC-CORE markers).
 * Builds on spi_stub.h for esp_err_t and the shared ESP_ERR_* codes. */
#pragma once
#include "spi_stub.h"
#define ESP_ERR_NO_MEM         0x101
#define ESP_ERR_NOT_SUPPORTED  0x10c

typedef int adc_unit_t;     /* ADC_UNIT_1 == 0, as in ESP-IDF */
typedef int adc_channel_t;
typedef int adc_atten_t;
typedef int adc_bitwidth_t;
#define ADC_BITWIDTH_12     12
#define ADC_ULP_MODE_DISABLE 0
typedef struct adc_oneshot_unit_ctx_t *adc_oneshot_unit_handle_t;
typedef struct { adc_unit_t unit_id; int ulp_mode; } adc_oneshot_unit_init_cfg_t;
typedef struct { adc_atten_t atten; adc_bitwidth_t bitwidth; } adc_oneshot_chan_cfg_t;
typedef struct adc_cali_ctx_t *adc_cali_handle_t;

/* Same capability macros as adc_cali_schemes.h: line fitting on the classic
 * ESP32 only, curve fitting everywhere else. */
#if CONFIG_IDF_TARGET_ESP32
  #define ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED   1
  #define ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED  0
#else
  #define ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED   0
  #define ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED  1
#endif
typedef struct { adc_unit_t unit_id; adc_channel_t chan; adc_atten_t atten; adc_bitwidth_t bitwidth; } adc_cali_curve_fitting_config_t;
typedef struct { adc_unit_t unit_id; adc_atten_t atten; adc_bitwidth_t bitwidth; uint32_t default_vref; } adc_cali_line_fitting_config_t;
typedef enum {
    ADC_CALI_LINE_FITTING_EFUSE_VAL_EFUSE_VREF = 0,
    ADC_CALI_LINE_FITTING_EFUSE_VAL_EFUSE_TP = 1,
    ADC_CALI_LINE_FITTING_EFUSE_VAL_DEFAULT_VREF = 2,
} adc_cali_line_fitting_efuse_val_t;

esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *c, adc_oneshot_unit_handle_t *h);
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t h, adc_channel_t ch, const adc_oneshot_chan_cfg_t *c);
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t h, adc_channel_t ch, int *raw);
esp_err_t adc_oneshot_del_unit(adc_oneshot_unit_handle_t h);
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *c, adc_cali_handle_t *h);
esp_err_t adc_cali_delete_scheme_curve_fitting(adc_cali_handle_t h);
esp_err_t adc_cali_create_scheme_line_fitting(const adc_cali_line_fitting_config_t *c, adc_cali_handle_t *h);
esp_err_t adc_cali_delete_scheme_line_fitting(adc_cali_handle_t h);
esp_err_t adc_cali_scheme_line_fitting_check_efuse(adc_cali_line_fitting_efuse_val_t *v);
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t h, int raw, int *mv);
