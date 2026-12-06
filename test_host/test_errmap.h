/* SPDX-License-Identifier: MIT */
/*
 * FIX 1 / 3 / 4 / 5. Included AFTER test_twai_rmt_ow.h / test_slave_roles.h / test_gpio.h: it drives the REAL
 * wrappers (extracted blocks) through the fakes of those headers.
 *  1. -EPERM (== -1) is the code of POSSESSION only: no driver failure of an SPI/UART/I2C master may come back as -1.
 *  3. twai_send: a timed-out transmit on a node that is not RUNNING is -ENETDOWN, not a quiet -ETIMEDOUT.
 *  4. 1-Wire: a TX-done wait that fails must not leave the RX channel armed (line stuck at -EIO).
 *  5. i2c_xfer: a timeout above ESPM_HW_TIMEOUT_MAX_MS is rejected with -EINVAL like the TWAI/RMT/1-Wire, slave-role and DAC/PWM/PCNT families.
 */
static int not_eperm(int rc) { return rc != -EPERM && rc != -1; }

static void em_i2c(void)
{
    printf("[errmap] I2C master\n");
    uint8_t b[8] = {0};
    static const struct { esp_err_t idf; int want; const char *n; } T[] = {
        { ESP_ERR_TIMEOUT,       -ETIMEDOUT, "TIMEOUT -> -ETIMEDOUT" },
        { ESP_FAIL,              -ENODEV,    "ESP_FAIL (no ACK) -> -ENODEV" },
        { ESP_ERR_INVALID_STATE, -EIO,       "bus / driver state error -> -EIO" },
        { ESP_ERR_INVALID_ARG,   -EINVAL,    "INVALID_ARG -> -EINVAL" },
    };
    for (unsigned i = 0; i < sizeof(T) / sizeof(T[0]); i++) {
        l4_reset(); master_up(F4_I2C); g_i2_cmd_rc = T[i].idf;
        int w = wrap_i2c_write(0, 0x50, b, 2), r = wrap_i2c_read(0, 0x50, b, 2), x = wrap_i2c_xfer(0, 0x50, b, 1, b, 1, 10);
        char m[160];
        snprintf(m, sizeof m, "i2c_write: %s", T[i].n);  CHECK(m, w == T[i].want && not_eperm(w));
        snprintf(m, sizeof m, "i2c_read:  %s", T[i].n);  CHECK(m, r == T[i].want && not_eperm(r));
        snprintf(m, sizeof m, "i2c_xfer:  %s", T[i].n);  CHECK(m, x == T[i].want && not_eperm(x));
    }
    l4_reset(); master_up(F4_I2C); g_i2_cmd_rc = ESP_FAIL;
    CHECK("a NACKed transfer on a HELD bus is never the possession code: -EPERM stays unique to espm_hw_io_check",
          wrap_i2c_write(0, 0x50, b, 2) != -EPERM);
    g_current = B;
    CHECK("...and a real non-owner still reads -EPERM (possession untouched)", wrap_i2c_write(0, 0x50, b, 2) == -EPERM && wrap_i2c_xfer(0, 0x50, b, 1, b, 1, 10) == -EPERM);
    /* init */
    l4_reset(); g_i2_param_rc = ESP_ERR_INVALID_ARG;
    CHECK("i2c_init: IDF rejects the pins (INVALID_ARG) -> -EINVAL, claim given back", wrap_i2c_init(0, P1, P2, 100000) == -EINVAL && s_bus.owner[ESPM_BUS_I2C][0] == 0);
    l4_reset(); g_i2_param_rc = ESP_FAIL;
    CHECK("i2c_init: param_config failure -> -EIO (not -1)", wrap_i2c_init(0, P1, P2, 100000) == -EIO);
    l4_reset(); g_i2_inst_rc = ESP_ERR_NO_MEM;
    CHECK("i2c_init: install NO_MEM -> -ENOMEM", wrap_i2c_init(0, P1, P2, 100000) == -ENOMEM);
    l4_reset(); g_i2_inst_rc = ESP_FAIL;
    CHECK("i2c_init: install failure -> -EIO (not -1)", wrap_i2c_init(0, P1, P2, 100000) == -EIO);
    /* FIX 5: the caller's timeout is capped, never passed raw */
    l4_reset(); master_up(F4_I2C);
    g_i2_last_ticks = 0;
    CHECK("i2c_xfer: a normal timeout is passed as is", wrap_i2c_xfer(0, 0x50, b, 1, b, 1, 100) == 2 && g_i2_last_ticks == pdMS_TO_TICKS(100));
    CHECK("i2c_xfer: the maximum is passed as is", wrap_i2c_xfer(0, 0x50, b, 1, b, 1, ESPM_HW_TIMEOUT_MAX_MS) == 2 && g_i2_last_ticks == pdMS_TO_TICKS(ESPM_HW_TIMEOUT_MAX_MS));
    CHECK("i2c_xfer: 0xFFFFFFFF is rejected with -EINVAL, never clamped",
          wrap_i2c_xfer(0, 0x50, b, 1, b, 1, 0xFFFFFFFFu) == -EINVAL);
    CHECK("i2c_xfer: one ms over the maximum is rejected with -EINVAL too", wrap_i2c_xfer(0, 0x50, b, 1, b, 1, ESPM_HW_TIMEOUT_MAX_MS + 1) == -EINVAL);
}

static void em_uart_spi(void)
{
    printf("[errmap] UART / SPI master\n");
    l4_reset(); g_u_param_rc = ESP_FAIL;
    CHECK("uart_init: param_config failure -> -EIO (not -1), claim given back", wrap_uart_init(1, 115200, P1, P2) == -EIO && s_bus.owner[ESPM_BUS_UART][1] == 0);
    l4_reset(); g_u_setpin_rc = ESP_ERR_INVALID_ARG;
    CHECK("uart_init: IDF rejects the pins (INVALID_ARG) -> -EINVAL", wrap_uart_init(1, 115200, P1, P2) == -EINVAL && s_bus.owner[ESPM_BUS_UART][1] == 0);
    l4_reset(); g_u_setpin_rc = ESP_FAIL;
    CHECK("uart_init: set_pin failure -> -EIO", wrap_uart_init(1, 115200, P1, P2) == -EIO);
    l4_reset(); g_u_inst_rc = ESP_FAIL;
    CHECK("uart_init: install failure -> -EIO (not -1)", wrap_uart_init(1, 115200, P1, P2) == -EIO);
    l4_reset(); g_u_inst_rc = ESP_ERR_NO_MEM;
    CHECK("uart_init: install NO_MEM -> -ENOMEM", wrap_uart_init(1, 115200, P1, P2) == -ENOMEM);
    l4_reset(); g_u_inst_rc = ESP_FAIL;
    CHECK("uart_init_ex: install failure -> -EIO (already true, kept)", wrap_uart_init_ex(1, 115200, P1, P2, 8, 1, 1) == -EIO);
    l4_reset(); master_up(F4_UART); uint8_t b[8]; g_u_read_rc = -1;
    CHECK("uart_read: the driver's -1 (parameter error) -> -EINVAL, not -EPERM", wrap_uart_read(1, b, 4, 5) == -EINVAL);
    /* SPI */
    l4_reset(); g_init_rc = ESP_FAIL;
    CHECK("spi_init: bus init failure -> -EIO (not -1), claim given back", wrap_spi_init(1, P1, P2, P3, 1000000, 0) == -EIO && s_bus.owner[ESPM_BUS_SPI][1] == 0);
    l4_reset(); g_init_rc = ESP_ERR_NO_MEM;
    CHECK("spi_init: bus init NO_MEM -> -ENOMEM", wrap_spi_init(1, P1, P2, P3, 1000000, 0) == -ENOMEM);
    l4_reset(); g_init_rc = ESP_ERR_INVALID_ARG;
    CHECK("spi_init: INVALID_ARG stays -EINVAL", wrap_spi_init(1, P1, P2, P3, 1000000, 0) == -EINVAL);
    l4_reset(); master_up(F4_SPI);
    static const struct { esp_err_t idf; int want; const char *n; } T[] = {
        { ESP_FAIL, -EIO, "queue failure -> -EIO" }, { ESP_ERR_INVALID_ARG, -EINVAL, "queue INVALID_ARG -> -EINVAL" },
        { ESP_ERR_TIMEOUT, -ETIMEDOUT, "queue TIMEOUT -> -ETIMEDOUT" },
    };
    for (unsigned i = 0; i < 3; i++) {
        g_queue_rc = T[i].idf;
        int r = wrap_spi_transfer(1, P5, b, b, 4, 20);
        char m[120]; snprintf(m, sizeof m, "spi_transfer: %s (never -1, never -EPERM)", T[i].n);
        CHECK(m, r == T[i].want && not_eperm(r));
    }
    g_queue_rc = ESP_OK;
    CHECK("spi_transfer: the lock is released after a refused enqueue (next transfer works), no buffer leak",
          wrap_spi_transfer(1, P5, b, b, 4, 20) == 0 && g_uaf == 0);
}

static void em_twai_ow(void)
{
    printf("[errmap] TWAI send / 1-Wire RX\n");
    uint8_t d[8] = {0};
    l3_reset(); g_current = A; wrap_twai_init(0, P1, P2, 500000);
    g_tw_tx_timeout_any = 1;
    CHECK("twai_send timing out on a RUNNING node -> -ETIMEDOUT (queue full, bus alive)", wrap_twai_send(0, 1, d, 1, false, false, 5) == -ETIMEDOUT);
    g_tw[0].st = TWAI_STATE_BUS_OFF;
    CHECK("twai_send timing out on a BUS_OFF node -> -ENETDOWN (not a silent -ETIMEDOUT)", wrap_twai_send(0, 1, d, 1, false, false, 5) == -ENETDOWN);
    g_tw[0].st = TWAI_STATE_RECOVERING;
    CHECK("twai_send timing out while RECOVERING -> -ENETDOWN", wrap_twai_send(0, 1, d, 1, false, false, 5) == -ENETDOWN);
    g_tw[0].st = TWAI_STATE_STOPPED;
    CHECK("twai_send timing out while STOPPED -> -ENETDOWN", wrap_twai_send(0, 1, d, 1, false, false, 5) == -ENETDOWN);
    g_tw[0].st = TWAI_STATE_RUNNING; g_tw_tx_timeout_any = 0;
    CHECK("sanity: the same node RUNNING again sends (0)", wrap_twai_send(0, 1, d, 1, false, false, 5) == 0);
    g_tw_tx_timeout_any = 0;

    /* FIX 4: the TX-done wait fails while RX is armed (ow_reset captures the line) */
    l3_reset(); g_current = A; g_rx_mode = 2; wrap_onewire_init(0, P1);
    CHECK("sanity: reset with a slave -> 1", (g_ow_present = 1, wrap_onewire_reset(0)) == 1);
    int dis0 = g_rmt_n_dis;
    g_tx_stall = 1;
    CHECK("1-Wire reset, TX-done wait fails -> -EIO", wrap_onewire_reset(0) == -EIO);
    CHECK("...and the armed receive was cancelled (rmt_disable called once)", g_rmt_n_dis == dis0 + 1);
    g_tx_stall = 0; g_tx_busy = NULL;   /* the train eventually ended on the wire */
    CHECK("...so the line is NOT stuck at -EIO: the next reset sees the slave again", wrap_onewire_reset(0) == 1);
}

static void test_errmap(void)
{
    CHECK("errmap: usable pins P1..P5 are set (test_slave_roles ran first)", P1 >= 0 && P5 >= 0);
    em_i2c();
    em_uart_spi();
    em_twai_ow();
    CHECK("errmap: no semaphore use after a memset", g_sem_bad == 0);
}
