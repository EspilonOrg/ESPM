/* SPDX-License-Identifier: MIT */
/*
 * espm.h - Public module API
 *
 * Include this file once in your module's .c file.
 * Do NOT include <stdio.h>, <stdlib.h> or <string.h> - this header
 * provides all equivalents through the ESPM syscall table.
 * It does provide <stdint.h>, <stddef.h> and <stdbool.h> (through espm_module.h):
 * bool, size_t and the fixed-width integer types need no include of yours. That
 * is part of the 1.x contract.
 *
 * Minimal module:
 *
 *   #include "espm.h"
 *
 *   void espm_exec(void) {
 *       printf("hello from module\n");
 *       gpio_set_dir(4, GPIO_OUTPUT);
 *       gpio_set(4, 1);
 *   }
 *
 * Callbacks (define only what your module needs):
 *
 *   espm_init(arg)   called once when the module loads - register commands here
 *   espm_exec()      module main task - runs in its own FreeRTOS task
 *   espm_stop()      called before unload - release resources, close sockets
 */

#ifndef ESPM_H
#define ESPM_H

#include "espm_module.h"

/* ── Internal syscall pointer ────────────────────────────────────────────────
 * Set by module_entry before any user callback. Advanced users can also
 * call sys->xxx() directly for clarity in complex code.
 * ─────────────────────────────────────────────────────────────────────────── */
static espm_sys_t *sys;

/* ── User callbacks ──────────────────────────────────────────────────────────
 * Define the ones you need. Unused callbacks are safely ignored.
 * ─────────────────────────────────────────────────────────────────────────── */
void espm_init(void *arg) __attribute__((weak));
void espm_exec(void)      __attribute__((weak));
void espm_stop(void)      __attribute__((weak));

/* ── module_entry - ESPM runtime entrypoint (provided - do not override) ────
 * ─────────────────────────────────────────────────────────────────────────── */
int module_entry(espm_sys_t *_sys, int cmd, void *arg) {
    sys = _sys;
    switch (cmd) {
        case ESPM_CMD_INIT: if (espm_init) espm_init(arg); break;
        case ESPM_CMD_EXEC: if (espm_exec) espm_exec();    break;
        case ESPM_CMD_STOP: if (espm_stop) espm_stop();    break;
    }
    return 0;
}

/* ── ABI version stamp (SDK obligation, not author discipline) ──────────────
 * "espm.h - include this file once in your module's .c file" above is why
 * this works: module_entry is defined by the SDK, not the module, and so is
 * this symbol, right next to it. Every module that compiles against this
 * header carries its ESPM_API_VERSION automatically, with no line for the
 * module author to remember or let go stale.
 *
 * The loader (espm_loader.c) reads espm_required_api as a GLOBAL or WEAK,
 * >=4-byte symbol at load time and refuses a module whose value exceeds this
 * firmware's ESPM_API_VERSION. A module that never included this header
 * declares nothing; the loader reads that as required_api=0, equivalent to
 * "targets any version". See ESPM_REQUIRE_API below for the manual opt-in.
 * ─────────────────────────────────────────────────────────────────────────── */
volatile uint32_t espm_required_api = ESPM_API_VERSION;

/* ═══════════════════════════════════════════════════════════════════════════
 * SYSCALL MACROS
 * Every macro below maps to a firmware function through the syscall table.
 * ═══════════════════════════════════════════════════════════════════════════ */

/* ── Basic ───────────────────────────────────────────────────────────────── */
#define printf(...)                  sys->printf(__VA_ARGS__)
#define snprintf(s, n, ...)          sys->snprintf(s, n, __VA_ARGS__)
#define malloc(sz)                   sys->malloc(sz)
#define free(ptr)                    sys->free(ptr)
#define delay_ms(ms)                 sys->delay_ms(ms)
#define delay_us(us)                 sys->delay_us(us)

/* String and memory - use these instead of declaring libc extern. */
#define strlen(s)                    sys->strlen(s)
#define strcmp(a, b)                 sys->strcmp((a), (b))
#define strncmp(a, b, n)             sys->strncmp((a), (b), (n))
#define memcpy(d, s, n)              sys->memcpy((d), (s), (n))
#define memset(d, c, n)              sys->memset((d), (c), (n))
#define memcmp(a, b, n)              sys->memcmp((a), (b), (n))

/* Encoding - both truncate to out_size and return the length written. */
#define hex_encode(in, n, out, sz)    sys->hex_encode((in), (n), (out), (sz))
#define base64_encode(in, n, out, sz) sys->base64_encode((in), (n), (out), (sz))

/* Poll this in any long-running loop and return when it turns
 * true - a background task created with task_create() has no other way to be
 * told to stop. A loop that never polls it runs to its natural end: the
 * module is listed ORPHANED (transient) until it does, then freed. If it
 * never ends, its memory and one of only 8 registry slots stay taken. */
#define should_exit()                sys->should_exit()
#define get_free_heap()              sys->get_free_heap()
#define get_time_us()                sys->get_time_us()
#define get_tick_count()             sys->get_tick_count()
#define random()                     sys->random()
#define random_bytes(buf, len)       sys->random_bytes(buf, len)
#define watchdog_feed()              sys->watchdog_feed()
#define reboot()                     sys->reboot()
#define get_chip_info(m, c, r)       sys->get_chip_info(m, c, r)

/* ── Memory (capabilities) ───────────────────────────────────────────────── */
#define caps_malloc(sz, caps)        sys->caps_malloc(sz, caps)
#define caps_free(ptr)               sys->caps_free(ptr)
#define caps_get_free(caps)          sys->caps_get_free(caps)

/* ── Logging ─────────────────────────────────────────────────────────────── */
#define log_write(lvl, tag, ...)     sys->log_write(lvl, tag, __VA_ARGS__)

/* ── GPIO ────────────────────────────────────────────────────────────────── */
#define gpio_set_dir(pin, mode)      sys->gpio_set_dir(pin, mode)
#define gpio_set(pin, level)         sys->gpio_set(pin, level)
#define gpio_get(pin)                sys->gpio_get(pin)

/* ── UART ────────────────────────────────────────────────────────────────── */
#define uart_init(port, baud, tx, rx)         sys->uart_init(port, baud, tx, rx)
#define uart_write(port, data, len)           sys->uart_write(port, data, len)
#define uart_read(port, buf, len, timeout_ms) sys->uart_read(port, buf, len, timeout_ms)

/* ── I2C ─────────────────────────────────────────────────────────────────── */
#define i2c_init(port, sda, scl, freq)        sys->i2c_init(port, sda, scl, freq)
#define i2c_write(port, addr, data, len)      sys->i2c_write(port, addr, data, len)
#define i2c_read(port, addr, buf, len)        sys->i2c_read(port, addr, buf, len)

/* ── Sockets (BSD-like) ──────────────────────────────────────────────────── */
#define sock_create(domain, type, proto)      sys->sock_create(domain, type, proto)
#define sock_connect(fd, addr, len)           sys->sock_connect(fd, addr, len)
#define sock_send(fd, buf, len, flags)        sys->sock_send(fd, buf, len, flags)
#define sock_recv(fd, buf, len, flags)        sys->sock_recv(fd, buf, len, flags)
#define sock_close(fd)                        sys->sock_close(fd)
#define sock_bind(fd, addr, len)              sys->sock_bind(fd, addr, len)
#define sock_listen(fd, backlog)              sys->sock_listen(fd, backlog)
#define sock_accept(fd, addr, addrlen)        sys->sock_accept(fd, addr, addrlen)
#define sock_select(fd, timeout_ms)           sys->sock_select(fd, timeout_ms)
#define sendto(fd, buf, len, fl, addr, al)    sys->sendto(fd, buf, len, fl, addr, al)
#define recvfrom(fd, buf, len, fl, addr, al)  sys->recvfrom(fd, buf, len, fl, addr, al)
#define setsockopt(fd, lvl, opt, val, len)    sys->setsockopt(fd, lvl, opt, val, len)

/* ── Network info ────────────────────────────────────────────────────────── */
#define dns_resolve(host, ip_out)             sys->dns_resolve(host, ip_out)
#define get_local_ip(ip_out, mask_out)        sys->get_local_ip(ip_out, mask_out)
#define get_arp_mac(ip, mac_out)              sys->get_arp_mac(ip, mac_out)
#define icmp_ping(ip, timeout_ms)             sys->icmp_ping(ip, timeout_ms)

/* ── WiFi ────────────────────────────────────────────────────────────────── */
#define wifi_scan_start()                     sys->wifi_scan_start()
#define wifi_scan_get(results, count)         sys->wifi_scan_get(results, count)
#define wifi_connect(ssid, pass)              sys->wifi_connect(ssid, pass)
#define wifi_disconnect()                     sys->wifi_disconnect()
#define wifi_set_channel(ch, ht)              sys->wifi_set_channel(ch, ht)
#define wifi_set_mac(mac)                     sys->wifi_set_mac(mac)
#define wifi_80211_tx(buf, len, seq)          sys->wifi_80211_tx(buf, len, seq)
#define wifi_get_ap_info(bssid, ssid, ch, rs) sys->wifi_get_ap_info(bssid, ssid, ch, rs)
#define ap_start(ssid, pass, ch, max)         sys->ap_start(ssid, pass, ch, max)
#define ap_stop()                             sys->ap_stop()
#define ap_get_clients(buf, count)            sys->ap_get_clients(buf, count)
#define promisc_start()                       sys->promisc_start()
#define promisc_stop()                        sys->promisc_stop()
#define promisc_read(buf, max_len)            sys->promisc_read(buf, max_len)
#define napt_enable(ip, en)                   sys->napt_enable(ip, en)
#define arp_send(op, sm, si, dm, di)          sys->arp_send(op, sm, si, dm, di)

/* ── BLE ─────────────────────────────────────────────────────────────────── */
#define ble_controller_init()                  sys->ble_controller_init()
#define ble_controller_deinit()                sys->ble_controller_deinit()
#define ble_scan(dur, results, count)          sys->ble_scan(dur, results, count)
#define ble_adv_start(data, len, itvl, addr)   sys->ble_adv_start(data, len, itvl, addr)
#define ble_adv_stop()                         sys->ble_adv_stop()
#define ble_set_addr(addr)                     sys->ble_set_addr(addr)
#define ble_connect(addr, type, timeout)       sys->ble_connect(addr, type, timeout)
#define ble_disconnect(hdl)                    sys->ble_disconnect(hdl)
#define ble_gatt_discover(hdl, svcs, cnt)      sys->ble_gatt_discover(hdl, svcs, cnt)
#define ble_gatt_chars(hdl, s, e, chrs, cnt)   sys->ble_gatt_chars(hdl, s, e, chrs, cnt)
#define ble_gatt_read(hdl, vh, buf, len)       sys->ble_gatt_read(hdl, vh, buf, len)
#define ble_gatt_write(hdl, vh, data, len)     sys->ble_gatt_write(hdl, vh, data, len)
#define ble_gatt_subscribe(hdl, cccd, n, i)    sys->ble_gatt_subscribe(hdl, cccd, n, i)
#define ble_gatt_notify_poll(vh, buf, len, to) sys->ble_gatt_notify_poll(vh, buf, len, to)
#define ble_gatt_set_timeout(ms)               sys->ble_gatt_set_timeout(ms)

/* ── Crypto ──────────────────────────────────────────────────────────────── */
#define sha256(in, len, out)                  sys->sha256(in, len, out)
#define hmac_sha256(k, kl, d, dl, out)        sys->hmac_sha256(k, kl, d, dl, out)
#define chacha20(k, n, ctr, in, len, out)     sys->chacha20(k, n, ctr, in, len, out)
#define crypto_encrypt(p, pl, out, cap)       sys->crypto_encrypt(p, pl, out, cap)
#define crypto_decrypt(in, il, out, cap)      sys->crypto_decrypt(in, il, out, cap)
#define tun_begin(dn, sn)                     sys->tun_begin(dn, sn)
#define tun_seal(p, pl, out, cap)             sys->tun_seal(p, pl, out, cap)
#define tun_open(in, il, out, cap)            sys->tun_open(in, il, out, cap)
#define hw_trng()                             sys->hw_trng()
#define hw_aes_block(k, in, out)              sys->hw_aes_block(k, in, out)
#define hw_sha256(data, len, out)             sys->hw_sha256(data, len, out)
#define hw_secure_boot()                      sys->hw_secure_boot()
#define hw_jtag_disabled()                    sys->hw_jtag_disabled()
#define hw_mac_raw()                          sys->hw_mac_raw()

/* ── Tasks ───────────────────────────────────────────────────────────────── */
#define task_create(fn, name, sw, arg, pri)   sys->task_create(fn, name, sw, arg, pri)
#define task_exit()                           sys->task_exit()
#define task_notify_wait(timeout_ms)          sys->task_notify_wait(timeout_ms)
#define task_notify_by_name(name, val)        sys->task_notify_by_name(name, val)

/* ── Sync primitives ─────────────────────────────────────────────────────── */
#define mutex_create()                        sys->mutex_create()
#define mutex_take(h, timeout_ms)             sys->mutex_take(h, timeout_ms)
#define mutex_give(h)                         sys->mutex_give(h)
#define mutex_delete(h)                       sys->mutex_delete(h)
#define queue_create(len, item_sz)            sys->queue_create(len, item_sz)
#define queue_send(h, item, timeout_ms)       sys->queue_send(h, item, timeout_ms)
#define queue_recv(h, item, timeout_ms)       sys->queue_recv(h, item, timeout_ms)
#define queue_delete(h)                       sys->queue_delete(h)

/* ── Server commands & messages ──────────────────────────────────────────── */
#define cmd_register(name, handler, ctx)      sys->cmd_register(name, handler, ctx)
#define cmd_unregister(name)                  sys->cmd_unregister(name)
#define msg_info(tag, msg, rid)               sys->msg_info(tag, msg, rid)
#define msg_result(tag, msg, rid)             sys->msg_result(tag, msg, rid)
#define msg_error(tag, msg, rid)              sys->msg_error(tag, msg, rid)
#define msg_data(tag, data, len, eof, rid)    sys->msg_data(tag, data, len, eof, rid)

/* ── NVS ─────────────────────────────────────────────────────────────────── */
#define nvs_set(key, data, len)               sys->nvs_set(key, data, len)
#define nvs_get(key, buf, len)                sys->nvs_get(key, buf, len)
#define nvs_del(key)                          sys->nvs_del(key)

/* ═══════════════════════════════════════════════════════════════════════════
 * CONSTANTS
 * ═══════════════════════════════════════════════════════════════════════════ */

/* GPIO */
#define GPIO_INPUT         0
#define GPIO_OUTPUT        1

/* Sockets - values mirror lwIP. Anything missing here ends up redefined by
 * hand in each module, which is how mod_network, mod_fakeap and mod_mitm each
 * grew their own copy of the same constants. */
#define AF_INET            2
#define SOCK_STREAM        1
#define SOCK_DGRAM         2
#define SOCK_RAW           3
#define IPPROTO_IP         0
#define IPPROTO_ICMP       1
#define IPPROTO_TCP        6
#define IPPROTO_UDP        17
#define MSG_DONTWAIT       0x40

#define SOL_SOCKET         0xfff
#define SO_REUSEADDR       0x0004
#define SO_BROADCAST       0x0020
#define SO_RCVTIMEO        0x1006
#define SO_SNDTIMEO        0x1005

/* SUPERSEDED: espm.h defines espm_required_api itself, right
 * next to module_entry, set to ESPM_API_VERSION automatically - no module
 * code has to ask for it any more (see the comment above module_entry). Do
 * NOT invoke this macro from a module that also includes espm.h: both define
 * the same global in the same translation unit, and the second definition is
 * a compile error, not a silent override. Left in place, unused, only for the
 * unlikely case a module builds against espm_module.h directly, without
 * espm.h, and wants to pin an ABI version by hand. */
#define ESPM_REQUIRE_API(n) \
    volatile uint32_t espm_required_api = (n)

/* Log levels */
#define LOG_NONE           0
#define LOG_ERROR          1
#define LOG_WARN           2
#define LOG_INFO           3
#define LOG_DEBUG          4
#define LOG_VERBOSE        5

/* Byte order helpers (ESP32 and ESP32-C6 are little-endian) */
#define htons(x)  ((uint16_t)(((uint16_t)(x) << 8) | ((uint16_t)(x) >> 8)))
#define ntohs(x)  htons(x)
#define htonl(x)  ((uint32_t)( \
    (((uint32_t)(x) & 0x000000FFu) << 24) | \
    (((uint32_t)(x) & 0x0000FF00u) <<  8) | \
    (((uint32_t)(x) & 0x00FF0000u) >>  8) | \
    (((uint32_t)(x) & 0xFF000000u) >> 24)))
#define ntohl(x)  htonl(x)

/* Build an IPv4 address in host byte order: ESPM_IP(192,168,1,1) */
#define ESPM_IP(a, b, c, d) \
    ((uint32_t)((a) << 24 | (b) << 16 | (c) << 8 | (d)))

/* ── sockaddr_in equivalent ──────────────────────────────────────────────────
 * Laid out like lwIP's struct sockaddr_in, because sock_connect, sock_bind,
 * sendto and recvfrom hand the address to lwIP as is: sin_len first, then an
 * 8-bit sin_family (not the 16-bit one of Linux). Fill it like this:
 *
 *   espm_sockaddr_t a = { 0 };
 *   a.sin_len    = sizeof(a);
 *   a.sin_family = AF_INET;
 *   a.sin_port   = htons(80);
 *   a.sin_addr   = htonl(ESPM_IP(192, 168, 1, 1));
 *   sock_connect(fd, &a, sizeof(a));
 * ─────────────────────────────────────────────────────────────────────────── */
typedef struct {
    uint8_t  sin_len;      /* sizeof(espm_sockaddr_t), that is 16 */
    uint8_t  sin_family;   /* AF_INET */
    uint16_t sin_port;     /* htons(port) */
    uint32_t sin_addr;     /* htonl(ip) */
    uint8_t  sin_zero[8];
} espm_sockaddr_t;

/* ── WiFi lifecycle (GPRS boards) ────────────────────────────────────────── */
#define wifi_init_sta()                       sys->wifi_init_sta()
#define wifi_deinit()                         sys->wifi_deinit()

/* ── Cellular modem ──────────────────────────────────────────────────────── */
#define modem_at(cmd, resp, len, timeout)     sys->modem_at(cmd, resp, len, timeout)
#define modem_signal(rssi, oper)              sys->modem_signal(rssi, oper)
#define modem_sms_send(number, msg)           sys->modem_sms_send(number, msg)

/* ── USB device ──────────────────────────────────────────────────────────── */
/* ESP32-S3 only (native USB-OTG). See espm_module.h for espm_usb_desc_t,
 * espm_usb_evt_t, espm_usb_hid_report_desc_t, and the USB_OK / USB_ERR_ /
 * USB_CLASS_ / USB_EVT_ constants. MSC uses sparse block backing: usb_msc_add
 * declares the geometry and usb_msc_set_block fills individual blocks. */
#define usb_dev_config(desc, classes)         sys->usb_dev_config(desc, classes)
#define usb_dev_start()                       sys->usb_dev_start()
#define usb_dev_stop()                        sys->usb_dev_stop()
#define usb_dev_mounted()                     sys->usb_dev_mounted()
#define usb_dev_poll_event(out, timeout_ms)   sys->usb_dev_poll_event(out, timeout_ms)
#define usb_hid_add(report_desc)              sys->usb_hid_add(report_desc)
#define usb_hid_ready()                       sys->usb_hid_ready()
#define usb_hid_send(rid, data, len)          sys->usb_hid_send(rid, data, len)
#define usb_hid_poll_output(rid, buf, max, to) sys->usb_hid_poll_output(rid, buf, max, to)
#define usb_msc_add(bc, bs)                   sys->usb_msc_add(bc, bs)
#define usb_msc_set_block(lba, data, len)     sys->usb_msc_set_block(lba, data, len)
#define usb_cdc_add()                         sys->usb_cdc_add()
#define usb_cdc_write(data, len)              sys->usb_cdc_write(data, len)
#define usb_cdc_read(buf, max, timeout_ms)    sys->usb_cdc_read(buf, max, timeout_ms)
#define usb_net_add(mac)                      sys->usb_net_add(mac)
#define usb_net_rx(frame, max, timeout_ms)    sys->usb_net_rx(frame, max, timeout_ms)
#define usb_net_tx(frame, len)                sys->usb_net_tx(frame, len)

/* ── USB host liveness query ──────────────────────────────────────────────── */
/* Query the host presence and transition timing (mount/unmount timestamps and
 * cycle count). See espm_module.h for espm_usb_liveness_t. */
#define usb_query_liveness(out)               sys->usb_query_liveness(out)

/* ── MSC demand-read streaming ───────────────────────────────────────────────── */
/* Retrieve pending read requests from cache-miss events and wait for block
 * readiness. See espm_module.h for syscall details. */
#define usb_msc_get_pending_read(l,c,m)       sys->usb_msc_get_pending_read(l,c,m)
#define usb_msc_wait_block_ready(t)           sys->usb_msc_wait_block_ready(t)

#endif /* ESPM_H */
