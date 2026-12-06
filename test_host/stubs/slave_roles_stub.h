/* SPDX-License-Identifier: MIT */
/* Host fakes for the ESP-IDF UART event API, the LEGACY I2C driver (master and
 * slave) and the SPI SLAVE driver, just enough for the UARTX-CORE / I2CS-CORE /
 * SPIS-CORE blocks of src/espm_syscall.c. Declarations mirror the IDF
 * (driver/uart.h, driver/i2c.h, driver/spi_slave.h) for the members the blocks
 * use. The fake drivers live in test_slave_roles.h. */
#pragma once
#include "twai_rmt_ow_stub.h"     /* esp_err_t, ESP_ERR_*, gpio_num_t, spi_stub.h */
#include "freertos/queue.h"
#ifndef ESP_ERR_NO_MEM
#define ESP_ERR_NO_MEM 0x101
#endif

/* ---- UART ---- */
typedef int uart_port_t;
typedef enum { UART_DATA_5_BITS, UART_DATA_6_BITS, UART_DATA_7_BITS, UART_DATA_8_BITS } uart_word_length_t;
typedef enum { UART_PARITY_DISABLE = 0, UART_PARITY_EVEN = 2, UART_PARITY_ODD = 3 } uart_parity_t;
typedef enum { UART_STOP_BITS_1 = 1, UART_STOP_BITS_1_5 = 2, UART_STOP_BITS_2 = 3 } uart_stop_bits_t;
typedef enum { UART_HW_FLOWCTRL_DISABLE = 0 } uart_hw_flowcontrol_t;
#define UART_SCLK_DEFAULT 0
#define UART_PIN_NO_CHANGE (-1)
typedef struct {
    int baud_rate; uart_word_length_t data_bits; uart_parity_t parity; uart_stop_bits_t stop_bits;
    uart_hw_flowcontrol_t flow_ctrl; int source_clk;
} uart_config_t;
/* same order as uart_event_type_t in driver/uart.h */
typedef enum { UART_DATA, UART_BREAK, UART_BUFFER_FULL, UART_FIFO_OVF, UART_FRAME_ERR, UART_PARITY_ERR,
               UART_DATA_BREAK, UART_PATTERN_DET, UART_EVENT_MAX } uart_event_type_t;
typedef struct { uart_event_type_t type; size_t size; bool timeout_flag; } uart_event_t;
bool uart_is_driver_installed(uart_port_t p);
esp_err_t uart_driver_delete(uart_port_t p);
esp_err_t uart_param_config(uart_port_t p, const uart_config_t *c);
esp_err_t uart_set_pin(uart_port_t p, int tx, int rx, int rts, int cts);
esp_err_t uart_driver_install(uart_port_t p, int rxbuf, int txbuf, int qsize, QueueHandle_t *q, int flags);
int uart_read_bytes(uart_port_t p, void *buf, uint32_t len, TickType_t t);
int uart_write_bytes_with_break(uart_port_t p, const void *src, size_t size, int brk_len);

/* ---- I2C legacy driver ---- */
typedef int i2c_port_t;
typedef enum { I2C_MODE_SLAVE = 0, I2C_MODE_MASTER } i2c_mode_t;
#define GPIO_PULLUP_ENABLE 1
typedef struct {
    i2c_mode_t mode; int sda_io_num; int scl_io_num; bool sda_pullup_en; bool scl_pullup_en;
    union {
        struct { uint32_t clk_speed; } master;
        struct { uint8_t addr_10bit_en; uint16_t slave_addr; uint32_t maximum_speed; } slave;
    };
} i2c_config_t;
typedef void *i2c_cmd_handle_t;
#define I2C_MASTER_WRITE 0
#define I2C_MASTER_READ  1
#define I2C_MASTER_ACK   0
#define I2C_MASTER_NACK  1
esp_err_t i2c_driver_delete(i2c_port_t p);
esp_err_t i2c_param_config(i2c_port_t p, const i2c_config_t *c);
esp_err_t i2c_driver_install(i2c_port_t p, i2c_mode_t m, size_t rx, size_t tx, int flags);
i2c_cmd_handle_t i2c_cmd_link_create(void);
void i2c_cmd_link_delete(i2c_cmd_handle_t c);
esp_err_t i2c_master_start(i2c_cmd_handle_t c);
esp_err_t i2c_master_stop(i2c_cmd_handle_t c);
esp_err_t i2c_master_write_byte(i2c_cmd_handle_t c, uint8_t b, bool ack_en);
esp_err_t i2c_master_write(i2c_cmd_handle_t c, const uint8_t *d, size_t n, bool ack_en);
esp_err_t i2c_master_read(i2c_cmd_handle_t c, uint8_t *d, size_t n, int ack);
esp_err_t i2c_master_read_byte(i2c_cmd_handle_t c, uint8_t *d, int ack);
esp_err_t i2c_master_cmd_begin(i2c_port_t p, i2c_cmd_handle_t c, TickType_t t);
int i2c_slave_write_buffer(i2c_port_t p, const uint8_t *d, int size, TickType_t t);
int i2c_slave_read_buffer(i2c_port_t p, uint8_t *d, size_t max, TickType_t t);

/* ---- SPI slave ---- */
typedef int spi_dma_chan_t;
typedef struct { int spics_io_num; uint32_t flags; int queue_size; uint8_t mode; } spi_slave_interface_config_t;
typedef struct { size_t length; size_t trans_len; const void *tx_buffer; void *rx_buffer; void *user; } spi_slave_transaction_t;
esp_err_t spi_slave_initialize(spi_host_device_t h, const spi_bus_config_t *b, const spi_slave_interface_config_t *s, spi_dma_chan_t dma);
esp_err_t spi_slave_free(spi_host_device_t h);
esp_err_t spi_slave_queue_trans(spi_host_device_t h, const spi_slave_transaction_t *t, TickType_t to);
esp_err_t spi_slave_get_trans_result(spi_host_device_t h, spi_slave_transaction_t **t, TickType_t to);
