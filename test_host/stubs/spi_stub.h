/* SPDX-License-Identifier: MIT */
/* Host fakes for the ESP-IDF SPI master driver + heap caps, just enough for
 * the SPI block of src/espm_syscall.c (extracted between SPI-CORE markers). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)
#define ESP_ERR_INVALID_ARG   0x102
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_TIMEOUT       0x107
typedef int spi_host_device_t;
typedef void *spi_device_handle_t;
#define SPI_DMA_CH_AUTO 3
#define MALLOC_CAP_DMA  8
typedef struct { int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num; int max_transfer_sz; } spi_bus_config_t;
typedef struct { int clock_speed_hz; int mode; int spics_io_num; int queue_size; } spi_device_interface_config_t;
typedef struct { size_t length; const void *tx_buffer; void *rx_buffer; } spi_transaction_t;
void *heap_caps_malloc(size_t n, uint32_t caps);
void heap_caps_free(void *p);
esp_err_t spi_bus_initialize(spi_host_device_t h, const spi_bus_config_t *c, int dma);
esp_err_t spi_bus_free(spi_host_device_t h);
esp_err_t spi_bus_add_device(spi_host_device_t h, const spi_device_interface_config_t *c, spi_device_handle_t *d);
esp_err_t spi_bus_remove_device(spi_device_handle_t d);
esp_err_t spi_device_queue_trans(spi_device_handle_t d, spi_transaction_t *t, TickType_t to);
esp_err_t spi_device_get_trans_result(spi_device_handle_t d, spi_transaction_t **t, TickType_t to);
