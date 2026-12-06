/* SPDX-License-Identifier: MIT */
/*
 * espm_syscall_defaults_install(): every slot an integration may leave unwired
 * starts as a refusal, so a module that calls it gets an error code instead of
 * a jump to address 0. The file under test has no ESP-IDF dependency, so it is
 * compiled as is.
 *
 * What is covered: the 43 slots at the end of espm_sys_t (SPI, ADC, TWAI, RMT,
 * 1-Wire, slave roles, UART framing, DAC, PWM, PCNT, GPIO group) and the 20 USB
 * slots the component does not wire itself. A slot appended to the table
 * later must be added to the defaults and to this test.
 */
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "../src/espm_syscall_defaults.c"

static int g_run, g_fail;
#define CHECK(name, cond) do { g_run++; if (cond) printf("  ok   %s\n", name); \
                               else { printf("  FAIL %s\n", name); g_fail++; } } while (0)
/* A NULL slot is reported, not called: calling it is the very crash the defaults exist to prevent. */
#define REFUSES(slot, args) CHECK(#slot " -> -ENOSYS", sys.slot != NULL && sys.slot args == -ENOSYS)

int main(void)
{
    static espm_sys_t sys;
    size_t i, nonnull = 0, tail_set = 0;
    size_t n = sizeof(sys) / sizeof(void *);
    size_t first = offsetof(espm_sys_t, spi_init);

    setvbuf(stdout, NULL, _IONBF, 0);
    printf("[syscall defaults] a slot nobody wired refuses with an error code (API %d)\n", ESPM_API_VERSION);
    CHECK("ESPM_API_VERSION is 2 (tunnel seal syscalls appended)", ESPM_API_VERSION == 2);

    memset(&sys, 0, sizeof(sys));
    espm_syscall_defaults_install(&sys);

    for (i = 0; i < n; i++)
        if (((void **)&sys)[i]) nonnull++;
    for (i = first / sizeof(void *); i < n; i++)
        if (((void **)&sys)[i]) tail_set++;
    CHECK("the table ends with exactly 43 slots after usb_msc_wait_block_ready",
          (sizeof(sys) - first) / sizeof(void *) == 43 &&
          first == offsetof(espm_sys_t, usb_msc_wait_block_ready) + sizeof(void *));
    CHECK("all 43 slots at the end of the table are set", tail_set == 43);
    CHECK("exactly 63 slots are set in all: those 43 and the 20 USB slots", nonnull == 63);
    CHECK("api_version is not touched", sys.api_version == 0);
    CHECK("the nine usb_raw slots are not touched (the component stubs them itself)",
          sys.usb_raw_set_descriptors == NULL && sys.usb_class_declare_malformation == NULL);

    uint8_t b[8] = {0}; size_t len = 0; uint32_t u32 = 0; int st = 0; bool bo = false;
    uint64_t u64 = 0; int16_t i16 = 0; uint16_t u16 = 0; uint8_t u8 = 0;
    espm_rmt_symbol_t sym[2]; memset(sym, 0, sizeof(sym));
    espm_usb_desc_t desc; memset(&desc, 0, sizeof(desc));
    espm_usb_evt_t ev; espm_usb_liveness_t lv;
    espm_usb_hid_report_desc_t rd = { b, 1 };

    REFUSES(spi_init, (1, 2, 3, 4, 1000000, 0));
    REFUSES(spi_transfer, (1, 5, b, b, 4, 10));
    REFUSES(uart_write_timeout, (1, b, 4, 10));
    REFUSES(i2c_xfer, (0, 0x50, b, 1, b, 1, 10));
    REFUSES(adc_read_mv, (1, 0));
    REFUSES(twai_recv, (0, &u32, b, &len, &bo, &bo, 10));
    REFUSES(twai_get_status, (0, &st, &u32, &u32));
    len = 2;
    REFUSES(rmt_rx_symbols, (0, sym, &len, 10));
    REFUSES(onewire_search_rom, (0, b, 1));
    REFUSES(spi_slave_poll_result, (1, b, 8, &len, 10));
    REFUSES(uart_init_ex, (1, 115200, 1, 3, 8, 0, 1));
    REFUSES(pcnt_get_count, (0, &i16));
    /* Not implemented in this release: the two slots exist for ABI stability and refuse (documented in espm_module.h). */
    REFUSES(gpio_get_mask, (0xff, &u64));
    REFUSES(gpio_set_mask, (0xff, 0x0f));
    REFUSES(tun_begin, (b, b));
    REFUSES(tun_seal, (b, 4, b, 4));
    REFUSES(tun_open, (b, 4, b, 4));

    /* The 20 USB slots. A host firmware with USB support overwrites them; any other integration gets this. */
    REFUSES(usb_dev_config, (&desc, USB_CLASS_HID));
    REFUSES(usb_dev_start, ());
    REFUSES(usb_dev_stop, ());
    REFUSES(usb_dev_mounted, ());
    REFUSES(usb_dev_poll_event, (&ev, 10));
    REFUSES(usb_hid_add, (&rd));
    REFUSES(usb_hid_ready, ());
    REFUSES(usb_hid_send, (1, b, 4));
    REFUSES(usb_hid_poll_output, (&u8, b, 8, 10));
    REFUSES(usb_msc_add, (100, 512));
    REFUSES(usb_msc_set_block, (0, b, 8));
    REFUSES(usb_cdc_add, ());
    REFUSES(usb_cdc_write, (b, 4));
    REFUSES(usb_cdc_read, (b, 8, 10));
    REFUSES(usb_net_add, (b));
    REFUSES(usb_net_rx, (b, 8, 10));
    REFUSES(usb_net_tx, (b, 4));
    REFUSES(usb_query_liveness, (&lv));
    REFUSES(usb_msc_get_pending_read, (&u32, &u16, 4));
    REFUSES(usb_msc_wait_block_ready, (10));

    printf("%d check(s), %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
