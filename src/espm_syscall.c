/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Syscall Table Initialization
 */
#include "espm_syscall.h"
#include "espm_module.h"
#include "espm_types.h"
#include "espm_registry.h"
#include "espm_hwguard.h"
#include "espm_syscall_defaults.h"
#include "espm_children.h"   /* espm_own_add / espm_own_drop: what a module holds is given back when it goes */

/*
 * Host firmware symbols - must be provided by the integrating project at link time.
 * If you use ESPM in your own firmware (not espilon-firmware), implement or stub:
 *
 *   volatile bool g_c3po_connected     - true when c3po channel is active
 *   int  espilon_cmd_register(...)   - register a named command in the c3po dispatcher
 *   void espilon_cmd_unregister(...) - remove a registered command
 *   bool msg_info(...)               - send informational message to c3po
 *   bool msg_result(...)             - send the result of a command to c3po
 *   bool msg_error(...)              - send error message to c3po
 *   bool msg_data(...)               - send binary data frame to c3po
 *   int  crypto_encrypt(...)         - AEAD encrypt a c3po frame
 *   int  crypto_decrypt(...)         - AEAD decrypt a c3po frame
 *
 * Stub example for projects that don't use the c3po messaging layer:
 *   volatile bool g_c3po_connected = false;
 *   int  espilon_cmd_register(...) { return -1; }
 *   void espilon_cmd_unregister(...) {}
 *   bool msg_info(...)   { return false; }
 *   bool msg_result(...) { return false; }
 *   bool msg_error(...)  { return false; }
 *   bool msg_data(...)   { return false; }
 *   int  crypto_encrypt(...) { return -1; }
 *   int  crypto_decrypt(...) { return -1; }
 */
extern volatile bool g_c3po_connected;

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_rom_sys.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2c.h"
#include "driver/spi_master.h"
#include "driver/spi_slave.h"
#include "driver/twai.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_encoder.h"
#include "driver/ledc.h"
#if SOC_DAC_SUPPORTED
#include "driver/dac_oneshot.h"
#endif
#if SOC_PCNT_SUPPORTED
#include "driver/pulse_cnt.h"
#endif
#include "esp_attr.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include <mbedtls/sha256.h>
#include <mbedtls/md.h>
#include <mbedtls/chacha20.h>
#include "nvs.h"
#include "espm_hw.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "esp_netif.h"
#include "esp_netif_net_stack.h"
#include "lwip/etharp.h"
#include "lwip/ip4_addr.h"
#include "lwip/tcpip.h"
#include "lwip/pbuf.h"
#include "netif/ethernet.h"
#include "esp_wifi.h"
#if defined(CONFIG_LWIP_IP_FORWARD) && defined(CONFIG_LWIP_IPV4_NAPT)
#include "lwip/lwip_napt.h"
#endif

#ifdef CONFIG_BT_NIMBLE_ENABLED
#include "nimble/nimble_port.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include "host/ble_hs_mbuf.h"
#include "os/os_mbuf.h"
#endif

static const char *TAG = "espm_sys";

/* ── wrappers ─────────────────────────────────────────────── */

static int wrap_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vprintf(fmt, ap);
    va_end(ap);
    return n;
}

static uint32_t wrap_get_free_heap(void)
{
    return (uint32_t)esp_get_free_heap_size();
}

static int64_t wrap_get_time_us(void)
{
    return esp_timer_get_time();
}

static uint32_t wrap_random(void)
{
    return esp_random();
}

/*
 * Every syscall a background loop passes through is a chance to unwind it.
 *
 * A module's background task cannot be stopped safely from outside - killing it
 * mid-operation can leave an lwIP lock held for good. Asking it to stop would
 * mean every module author remembering to ask, which is a contract that gets
 * forgotten. But such a loop always yields somewhere: one that never yields
 * starves the CPU and the watchdog kills it anyway. So the firmware already
 * owns every point where the loop re-enters module code, and can simply decline
 * to hand control back once the module is being torn down.
 *
 * The task stops inside a firmware call, holding nothing of the module's, and
 * the author wrote nothing special - just an ordinary `while (1) { ...;
 * delay_ms(10); }`.
 *
 * Checked on the way out rather than on the way in: a task sleeping for a
 * second should notice as soon as it wakes, not a second later.
 */
#define ESPM_CHILD_CHECKPOINT()                     \
    do {                                            \
        if (espm_child_should_stop())               \
            espm_child_stop_now();  /* no return */ \
    } while (0)

/* Milliseconds a module asks to wait -> ticks. pdMS_TO_TICKS multiplies in 32 bits, so a large request wrapped: 42949673 ms became 0 ticks (no
 * wait at all) and UINT32_MAX became 11.9 hours. UINT32_MAX is "wait for ever" (portMAX_DELAY); every other value is converted in 64 bits and
 * held below portMAX_DELAY, so a long wait stays a wait and never turns into an unbounded one by accident. */
/* TICKS-CORE-BEGIN */
static TickType_t espm_ms_to_ticks(uint32_t ms)
{
    if (ms == UINT32_MAX) return portMAX_DELAY;
    uint64_t t = ((uint64_t)ms * (uint64_t)configTICK_RATE_HZ) / 1000u;
    return (t >= (uint64_t)portMAX_DELAY) ? (TickType_t)(portMAX_DELAY - 1) : (TickType_t)t;
}
/* TICKS-CORE-END */

static void wrap_delay_ms(uint32_t ms)
{
    vTaskDelay(espm_ms_to_ticks(ms));
    ESPM_CHILD_CHECKPOINT();
}

/* Hard ceiling on a busy-wait a module can request. Sub-millisecond timing is
 * the legitimate use - a bit-bang sequence, a signal measurement. Anything
 * longer belongs in delay_ms(), which yields. Clamped rather than refused so a
 * module cannot be surprised by a call that silently did nothing. */
#define ESPM_DELAY_US_MAX 5000u

static void wrap_delay_us(uint32_t us)
{
    if (us > ESPM_DELAY_US_MAX) {
        us = ESPM_DELAY_US_MAX;
    }
    esp_rom_delay_us(us);
}

/* Encoding helpers. Both honour out_size and truncate rather than overflow,
 * and return the number of characters written excluding the terminator, or -1
 * if the buffer cannot even hold one. */
static int wrap_hex_encode(const uint8_t *in, size_t in_len,
                           char *out, size_t out_size)
{
    static const char H[] = "0123456789abcdef";
    if (!in || !out || out_size == 0) return -1;
    size_t n = 0;
    for (size_t i = 0; i < in_len && n + 2 < out_size; i++) {
        out[n++] = H[(in[i] >> 4) & 0xF];
        out[n++] = H[in[i] & 0xF];
    }
    out[n] = '\0';
    return (int)n;
}

static int wrap_base64_encode(const uint8_t *in, size_t in_len,
                              char *out, size_t out_size)
{
    static const char B[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    if (!in || !out || out_size == 0) return -1;
    size_t n = 0, i = 0;
    while (i < in_len && n + 4 < out_size) {
        uint32_t v = (uint32_t)in[i] << 16;
        size_t have = 1;
        if (i + 1 < in_len) { v |= (uint32_t)in[i + 1] << 8; have++; }
        if (i + 2 < in_len) { v |= (uint32_t)in[i + 2];      have++; }
        out[n++] = B[(v >> 18) & 0x3F];
        out[n++] = B[(v >> 12) & 0x3F];
        out[n++] = have > 1 ? B[(v >> 6) & 0x3F] : '=';
        out[n++] = have > 2 ? B[v & 0x3F]        : '=';
        i += 3;
    }
    out[n] = '\0';
    return (int)n;
}

static void wrap_reboot(void)
{
    esp_restart();
}

static int wrap_get_chip_info(uint32_t *model, uint32_t *cores, uint32_t *rev)
{
    esp_chip_info_t info;
    esp_chip_info(&info);
    if (model)  *model  = (uint32_t)info.model;
    if (cores)  *cores  = (uint32_t)info.cores;
    if (rev)    *rev    = (uint32_t)info.revision;
    return 0;
}

static void *wrap_caps_malloc(size_t size, uint32_t caps)
{
    /* Modules must not self-allocate executable (IRAM) memory - that would
     * bypass the ELF loader and allow unsigned code injection. */
    if (caps & MALLOC_CAP_EXEC)
        return NULL;
    void *p = heap_caps_malloc(size, caps);
    if (p) (void)espm_own_add(ESPM_OWN_MEM, (intptr_t)p);   /* given back if the module is unloaded still holding it */
    return p;
}

static void wrap_caps_free(void *ptr)
{
    if (ptr) espm_own_drop(ESPM_OWN_MEM, (intptr_t)ptr);
    heap_caps_free(ptr);
}

/* Gives back one resource a module still held when it was unloaded or killed (see espm_children.h). */
void espm_syscall_own_release(int kind, intptr_t value)
{
    switch ((espm_own_kind_t)kind) {
    case ESPM_OWN_SOCK:  (void)close((int)value);                       break;
    case ESPM_OWN_MUTEX: vSemaphoreDelete((SemaphoreHandle_t)value);    break;
    case ESPM_OWN_QUEUE: vQueueDelete((QueueHandle_t)value);            break;
    case ESPM_OWN_MEM:   heap_caps_free((void *)value);                 break;
    }
}

static size_t wrap_caps_get_free(uint32_t caps)
{
    return heap_caps_get_free_size(caps);
}

static int wrap_sha256(const void *in, size_t len, void *out)
{
    if (!in || !out) return -1;
    return mbedtls_sha256((const unsigned char *)in, len,
                          (unsigned char *)out, 0 /* is224 = false */);
}

/* ERRMAP-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained)
 * IDF esp_err_t -> negative errno for module-facing wrappers. -EPERM (== -1) is the
 * code of POSSESSION (espm_hw_io_check) and of a forbidden pin ONLY: a driver error
 * is never mapped to it, and no wrapper returns a literal -1 (it IS -EPERM, a module
 * decodes it as "bus not claimed"). A positive esp_err_t (0x102...) must never leak
 * either: a module's `if (rc < 0)` would not see it. */
static int espm_errno_from_idf(esp_err_t e)
{
    switch (e) {
    case ESP_OK:               return 0;
    case ESP_ERR_INVALID_ARG:  return -EINVAL;
    case ESP_ERR_TIMEOUT:      return -ETIMEDOUT;
    default:                   return -EIO;
    }
}
/* Driver install/config: a driver somebody else installed, or no memory, say so. */
static int espm_install_errno(esp_err_t e)
{
    if (e == ESP_ERR_INVALID_STATE) return -EBUSY;
    if (e == ESP_ERR_NO_MEM)        return -ENOMEM;
    return espm_errno_from_idf(e);
}
/* I2C master transfer: ESP_FAIL is "the slave did not ACK" (legacy driver). */
static int espm_i2c_errno_from_idf(esp_err_t e)
{
    return (e == ESP_FAIL) ? -ENODEV : espm_errno_from_idf(e);
}
/* ERRMAP-CORE-END */

/* GPIO-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
/*
 * GPIO whitelist: the per-SoC table lives in espm_hwguard.h (shared with the
 * host tests). Covers every target we build, not just the classic ESP32.
 */
static bool gpio_is_allowed(int pin)
{
    return espm_pin_allowed(pin);
}

/*
 * The module-facing values are GPIO_INPUT=0 / GPIO_OUTPUT=1 (espm.h). They are
 * NOT ESP-IDF's gpio_mode_t (0=DISABLE, 1=INPUT, 2=OUTPUT): a direct cast
 * would turn OUTPUT into INPUT and INPUT into DISABLE. Map explicitly, and
 * never hand an arbitrary value to the IDF.
 */
static int wrap_gpio_set_dir(int pin, int mode)
{
    gpio_mode_t m;
    if (!gpio_is_allowed(pin)) return -EPERM;
    switch (mode) {
    case 0 /* GPIO_INPUT  */: m = GPIO_MODE_INPUT;  break;
    case 1 /* GPIO_OUTPUT */: m = GPIO_MODE_OUTPUT; break;
    default: return -EINVAL;
    }
    /* An input-only pad (ESP32 34-39) can never be an output: refused here, not
     * left to the IDF whose ESP_ERR_INVALID_ARG (0x102, POSITIVE) a module's
     * `< 0` test does not see. */
    if (m == GPIO_MODE_OUTPUT && !espm_pin_can_output(pin)) return -EINVAL;
    return espm_errno_from_idf(gpio_set_direction((gpio_num_t)pin, m));
}

static int wrap_gpio_set(int pin, int level)
{
    if (!gpio_is_allowed(pin)) return -EPERM;
    if (!espm_pin_can_output(pin)) return -EINVAL;   /* input-only pad: the level would go nowhere */
    return espm_errno_from_idf(gpio_set_level((gpio_num_t)pin, (uint32_t)level));
}

/* Level 0/1, or -EPERM for a forbidden pin. Input-only pads (34-39) are legal here. */
static int wrap_gpio_get(int pin)
{
    if (!gpio_is_allowed(pin)) return -EPERM;
    return gpio_get_level((gpio_num_t)pin);
}
/* GPIO-CORE-END */

static uint32_t wrap_get_tick_count(void)
{
    return (uint32_t)xTaskGetTickCount();
}

/*
 * TLS slot 1: watchdog handle stored as (handle + 1) so that:
 *   0 (NULL) = not registered / not yet initialised
 *   N        = watchdog handle (N - 1)
 * This avoids the NULL == handle-0 confusion.
 */
#define ESPM_WDT_TLS_SLOT  1  /* slot 0 is pthread's - see espm_registry.c */

extern espm_err_t espm_watchdog_feed(int handle);

static void wrap_watchdog_feed(void)
{
    int encoded = (int)(intptr_t)pvTaskGetThreadLocalStoragePointer(NULL, ESPM_WDT_TLS_SLOT);
    if (encoded > 0)                      /* 0 = unregistered */
        espm_watchdog_feed(encoded - 1);  /* decode handle */
    ESPM_CHILD_CHECKPOINT();
}

static int wrap_task_notify_wait(uint32_t timeout_ms)
{
    /* Non-zero return = stop notification received → daemon must exit EXEC. */
    int rc = (int)ulTaskNotifyTake(pdTRUE, espm_ms_to_ticks(timeout_ms));
    if (rc != 0) {
        /* Non-zero is NOT proof of a stop (index 0 is shared, SMP IPC can
         * bump it). The registry decides: it only records consumption if
         * unload requested a stop and we are the main task. */
        espm_registry_mark_stop_consumed(xTaskGetCurrentTaskHandle());
    }
    ESPM_CHILD_CHECKPOINT();
    return rc;
}

static void wrap_log_write(int level, const char *tag, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    esp_log_writev((esp_log_level_t)level, tag, fmt, ap);
    va_end(ap);
}

static int wrap_snprintf(char *str, size_t size, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(str, size, fmt, ap);
    va_end(ap);
    return n;
}

#include "espm_children.h"   /* espm_registry_child_create() */
#include "espm_registry_priv.h"   /* espm_registry_region_enter/leave: the calls a task is not killed inside */

/* Caps: 8192-byte stack max (xTaskCreate depth is BYTES on all archs, StackType_t = uint8_t). The priority is not refused above the ceiling, it is LOWERED
 * to it: the firmware keeps its control tasks (the communication task, the command worker) above the ceiling, so a module task that loops or floods
 * the link cannot starve the channel that stops it, and a module that asks for more than it can have (mod_redteam asks for 5 and 6) still starts, at the
 * ceiling. A negative priority is nonsense and is still refused. */
#define ESPM_TASK_STACK_MAX   8192u   /* BYTES (8 KB), not words - portal_http needs 8192 */
#define ESPM_TASK_PRIO_MAX    ((uint32_t)ESPM_MODULE_TASK_PRIO_MAX)   /* espm_registry.h: one ceiling for the main task of a module and for the tasks it makes */
_Static_assert(ESPM_MODULE_TASK_PRIO_MAX >= 1 && ESPM_MODULE_TASK_PRIO_MAX < 8,
               "the ceiling of module task priorities stays below the watchdog's and espm_reap's (8)");

static int wrap_task_create(void (*fn)(void *), const char *name,
                             uint32_t stack_bytes, void *arg, int priority)
{
    if (stack_bytes > ESPM_TASK_STACK_MAX || priority < 0)
        return -1;
    if ((uint32_t)priority > ESPM_TASK_PRIO_MAX)
        priority = (int)ESPM_TASK_PRIO_MAX;

    /* The registry creates the task AND records it as this module's child
     * under one hold of its lock. Recording it here, after xTaskCreate,
     * left a window in which a child of higher priority ran to task_exit()
     * before it was known, and was then recorded dead. */
    if (espm_registry_child_create(fn, name, stack_bytes, arg,
                                   (UBaseType_t)priority) != pdPASS) {
        return -1;
    }
    return 0;
}

static void wrap_task_exit(void)
{
    /* Only a task made by task_create is the module's to delete. The main task has its own end (it returns from the entry point), and a command
     * handler runs on the firmware's worker: deleting that would stop every later command of the device. Anything else returns to the caller. */
    if (!espm_registry_child_leave()) {
        ESP_LOGE("espm", "task_exit called from a task that task_create did not make - ignored");
        return;
    }
    vTaskDelete(NULL);
}

/* Has this module been asked to stop?
 *
 * Answers for whichever module owns the calling task - main task, a command
 * handler, or a child spawned by either. A background loop that polls this and
 * returns lets its module unload cleanly; one that never polls forces the
 * teardown to give up and orphan the slot rather than free memory under it. */
static bool wrap_should_exit(void)
{
    return espm_registry_should_exit();
}

static int wrap_setsockopt(int fd, int level, int optname,
                           const void *optval, uint32_t optlen)
{
    return setsockopt(fd, level, optname, optval, (socklen_t)optlen);
}

static int wrap_sock_select(int fd, int timeout_ms)
{
    fd_set rset;
    FD_ZERO(&rset);
    FD_SET(fd, &rset);

    if (timeout_ms < 0) {
        /* infinite */
        return select(fd + 1, &rset, NULL, NULL, NULL);
    }
    struct timeval tv;
    tv.tv_sec  = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    return select(fd + 1, &rset, NULL, NULL, &tv);
}

static int wrap_get_arp_mac(uint32_t ip_host, uint8_t mac_out[6])
{
    if (!mac_out) return -1;

    esp_netif_t *netif_h = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!netif_h) netif_h = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (!netif_h) return -1;

    struct netif *lwip_netif = (struct netif *)esp_netif_get_netif_impl(netif_h);
    if (!lwip_netif) return -1;

    ip4_addr_t ip4;
    IP4_ADDR(&ip4,
             (uint8_t)(ip_host >> 24), (uint8_t)(ip_host >> 16),
             (uint8_t)(ip_host >>  8), (uint8_t)(ip_host));

    struct eth_addr  *eth_ret = NULL;
    const ip4_addr_t *ip_ret  = NULL;
    ssize_t idx;

    /* etharp_find_addr must be called with lwIP core lock held */
    LOCK_TCPIP_CORE();
    idx = etharp_find_addr(lwip_netif, &ip4, &eth_ret, &ip_ret);
    if (idx >= 0 && eth_ret)
        memcpy(mac_out, eth_ret->addr, 6);
    UNLOCK_TCPIP_CORE();

    return (idx >= 0 && eth_ret) ? 0 : -1;
}

/* ── WiFi scan wrappers ───────────────────────────────────────── */

/*
 * Blocking active scan on all channels with default config.
 * Takes ~120 ms/channel → ~3-5 s total.  Caller must be in a task context
 * (not a WiFi event handler).  The TCP link survives because lwIP retransmits
 * any packets dropped while the radio is busy scanning.
 */
static int wrap_wifi_scan_start(void)
{
    esp_err_t err = esp_wifi_scan_start(NULL, true /* blocking */);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "wifi_scan_start: err 0x%x", err);
        return -1;
    }
    return 0;
}

/*
 * Copy up to *count APs into the caller's espm_ap_record_t[] array.
 * On return, *count holds the number of records actually written.
 * The ESP-IDF wifi_ap_record_t is allocated on the heap to avoid
 * blowing the caller's stack.
 */
static int wrap_wifi_scan_get(void *results, uint16_t *count)
{
    if (!results || !count) return -1;

    uint16_t found = 0;
    if (esp_wifi_scan_get_ap_num(&found) != ESP_OK || found == 0) {
        *count = 0;
        return 0;
    }

    uint16_t n = (found < *count) ? found : *count;
    *count = 0;

    wifi_ap_record_t *raw = (wifi_ap_record_t *)
        heap_caps_malloc(n * sizeof(wifi_ap_record_t), MALLOC_CAP_DEFAULT);
    if (!raw) return -1;

    uint16_t got = n;
    esp_err_t err = esp_wifi_scan_get_ap_records(&got, raw);
    if (err != ESP_OK) {
        heap_caps_free(raw);
        return -1;
    }

    espm_ap_record_t *out = (espm_ap_record_t *)results;
    for (uint16_t i = 0; i < got; i++) {
        memcpy(out[i].bssid, raw[i].bssid, 6);
        memcpy(out[i].ssid,  raw[i].ssid,  32);
        out[i].ssid[32]  = '\0';
        out[i].channel   = raw[i].primary;
        out[i].rssi      = raw[i].rssi;
        out[i].authmode  = (uint8_t)raw[i].authmode;
    }
    *count = got;

    heap_caps_free(raw);
    return 0;
}

static int wrap_get_local_ip(uint32_t *ip_out, uint32_t *mask_out)
{
    /* Try STA first, then AP */
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!netif)  netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (!netif)  return -1;
    esp_netif_ip_info_t info;
    if (esp_netif_get_ip_info(netif, &info) != ESP_OK) return -1;
    if (ip_out)   *ip_out   = (uint32_t)ntohl(info.ip.addr);
    if (mask_out) *mask_out = (uint32_t)ntohl(info.netmask.addr);
    return 0;
}

/* ── Command registration wrappers ───────────────────────────── */
/*
 * crypto.c - server session encrypt/decrypt exposed to modules.
 * Same key that the comm layer uses for server frames.
 */
extern int crypto_encrypt(const uint8_t *plain, size_t plain_len,
                           uint8_t *out, size_t out_cap);
extern int crypto_decrypt(const uint8_t *in, size_t in_len,
                           uint8_t *out, size_t out_cap);

/*
 * Tunnel seal hooks, provided by the firmware (components/comm). Weak: a build
 * that does not define them keeps the -ENOSYS defaults installed below.
 */
extern int espm_fw_tun_begin(const uint8_t *dev_nonce, const uint8_t *srv_nonce) __attribute__((weak));
extern int espm_fw_tun_seal(const void *plain, size_t plain_len, void *out, size_t out_cap) __attribute__((weak));
extern int espm_fw_tun_open(const void *in, size_t in_len, void *out, size_t out_cap) __attribute__((weak));

/*
 * These call into core/process.c at link time.
 * No include needed - extern declarations avoid the circular dep
 * (core PRIV_REQUIRES espm; espm must not REQUIRES core).
 */
extern int  espilon_cmd_register(const char *name, espm_cmd_handler_t handler,
                                 const char *module_name, void *module_ctx);
extern void espilon_cmd_unregister(const char *name);

/* msg_* are defined in core/messages.c */
extern bool msg_info  (const char *src, const char *msg, const char *req);
extern bool msg_result(const char *src, const char *msg, const char *req);
extern bool msg_error (const char *src, const char *msg, const char *req);
extern bool msg_data  (const char *src, const void *data, size_t len,
                       bool eof, const char *req);

static int wrap_cmd_register(const char *name, espm_cmd_handler_t handler,
                             void *module_ctx)
{
    /*
     * The module task name equals the module name - set by
     * xTaskCreatePinnedToCore(... config->name ...) in espm_registry.c.
     * This lets us identify which module is registering without extra TLS.
     */
    const char *module_name = pcTaskGetName(NULL);
    return espilon_cmd_register(name, handler, module_name, module_ctx);
}

static void wrap_cmd_unregister(const char *name)
{
    espilon_cmd_unregister(name);
}

/*
 * Module output is suppressed for a short window across a WiFi mode switch,
 * not latched off until a reconnect that may never come.
 *
 * ap_start/ap_stop used to write g_c3po_connected = false and rely on the
 * comment's own promise that "tcp_client_task will restore it after the
 * reconnect handshake completes". When the socket survives the mode switch -
 * the ordinary case, where the AP interface comes up alongside the station and
 * the TCP connection is never dropped - there is no reconnect, nothing ever
 * restores the flag, and the device goes mute for module output for the rest
 * of its uptime while still accepting and executing every command it is sent.
 *
 * That is what made the test commands time out on handlers that had in fact run to
 * completion. After a test raised and lowered a fake AP, mod_network sniffed for
 * exactly the 5000 ms it was asked for - the board's own log shows
 * ic_enable_sniffer and ic_disable_sniffer 5.012 s apart - called msg_data
 * three times and msg_result once, and every one of them was dropped here. An
 * operator reads that as "the module is broken".
 *
 * A deadline cannot latch. The cost of getting its length wrong is a few
 * hundred milliseconds of dropped module output during the switch, which is
 * exactly what the suppression was for.
 */
#define ESPM_MSG_SUPPRESS_MS 1500
static volatile TickType_t s_msg_suppress_until;

static void msg_suppress_for_mode_switch(void)
{
    s_msg_suppress_until = xTaskGetTickCount() + pdMS_TO_TICKS(ESPM_MSG_SUPPRESS_MS);
}

static bool msg_path_open(void)
{
    if (!g_c3po_connected) return false;
    TickType_t until = s_msg_suppress_until;
    return until == 0 || (int32_t)(xTaskGetTickCount() - until) >= 0;
}

static bool wrap_msg_info(const char *tag, const char *msg, const char *req)
{
    if (!msg_path_open()) return false;
    return msg_info(tag, msg, req);
}

static bool wrap_msg_result(const char *tag, const char *msg, const char *req)
{
    if (!msg_path_open()) return false;
    return msg_result(tag, msg, req);
}

static bool wrap_msg_error(const char *tag, const char *msg, const char *req)
{
    if (!msg_path_open()) return false;
    return msg_error(tag, msg, req);
}

static bool wrap_msg_data(const char *tag, const void *data, size_t len,
                          bool eof, const char *req)
{
    if (!msg_path_open()) return false;
    return msg_data(tag, data, len, eof, req);
}

/* ── Socket wrappers ──────────────────────────────────────────── */

static int wrap_sock_create(int domain, int type, int proto)
{
    int fd = socket(domain, type, proto);
    if (fd >= 0) (void)espm_own_add(ESPM_OWN_SOCK, fd);
    return fd;
}

static int wrap_sock_connect(int fd, const void *addr, uint32_t len)
{
    return connect(fd, (const struct sockaddr *)addr, (socklen_t)len);
}

static int wrap_sock_send(int fd, const void *buf, size_t len, int flags)
{
    return (int)send(fd, buf, len, flags);
}

static int wrap_sock_recv(int fd, void *buf, size_t len, int flags)
{
    return (int)recv(fd, buf, len, flags);
}

static int wrap_sock_close(int fd)
{
    espm_own_drop(ESPM_OWN_SOCK, fd);   /* forgotten before the close: the number may be handed out again the moment it is closed */
    return close(fd);
}

static int wrap_sendto(int fd, const void *buf, size_t len, int flags,
                       const void *addr, uint32_t addrlen)
{
    return (int)sendto(fd, buf, len, flags,
                       (const struct sockaddr *)addr, (socklen_t)addrlen);
}

static int wrap_recvfrom(int fd, void *buf, size_t len, int flags,
                         void *addr, uint32_t *addrlen)
{
    /* Guard: if addr is provided, addrlen must be too */
    if (addr && !addrlen) return -1;
    socklen_t sl = addr ? (socklen_t)*addrlen : 0;
    int r = (int)recvfrom(fd, buf, len, flags,
                          addr ? (struct sockaddr *)addr : NULL,
                          addr ? &sl : NULL);
    if (addr && addrlen) *addrlen = (uint32_t)sl;
    return r;
}

static int wrap_dns_resolve(const char *hostname, uint32_t *ip_out)
{
    if (!hostname || !ip_out) return -1;
    struct addrinfo hints;
    struct addrinfo *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(hostname, NULL, &hints, &res) != 0 || !res) return -1;
    struct sockaddr_in *sin = (struct sockaddr_in *)res->ai_addr;
    *ip_out = (uint32_t)ntohl(sin->sin_addr.s_addr);
    freeaddrinfo(res);
    return 0;
}

/* ── sock_bind wrapper ──────────────────────────────── */

static int wrap_sock_bind(int fd, const void *addr, uint32_t len)
{
    return bind(fd, (const struct sockaddr *)addr, (socklen_t)len);
}

/* ── AP mode wrappers ───────────────────────────────── */

static int wrap_ap_start(const char *ssid, const char *password,
                         uint8_t channel, uint8_t max_conn)
{
    if (!ssid || !ssid[0]) return -1;

    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err != ESP_OK) return -1;

    wifi_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    strlcpy((char *)cfg.ap.ssid, ssid, sizeof(cfg.ap.ssid));
    cfg.ap.ssid_len      = (uint8_t)strlen(ssid);
    cfg.ap.channel       = channel ? channel : 6;
    cfg.ap.max_connection = max_conn ? max_conn : 4;

    if (password && password[0]) {
        if (strlen(password) < 8) {
            /* WPA2 requires at minimum 8 characters - reject rather than fall back silently */
            ESP_LOGE(TAG, "ap_start: password too short (min 8 chars)");
            return -1;
        }
        strlcpy((char *)cfg.ap.password, password, sizeof(cfg.ap.password));
        cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        cfg.ap.authmode = WIFI_AUTH_OPEN;
    }

    err = esp_wifi_set_config(WIFI_IF_AP, &cfg);
    if (err != ESP_OK) return -1;

    /* Ensure the default AP netif exists - safe to call multiple times */
    esp_netif_t *ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (!ap_netif) {
        ap_netif = esp_netif_create_default_wifi_ap();
        if (!ap_netif) return -1;
    }

    /* WiFi mode switch (STA->APSTA) briefly disrupts the server connection, so
     * module output is held back while the socket settles. See
     * msg_suppress_for_mode_switch() for why this is a deadline and no longer
     * a flag waiting on a reconnect that usually never comes. No waiting here:
     * this runs inside tcp_client_task's call stack. */
    msg_suppress_for_mode_switch();
    ESP_LOGI(TAG, "ap_start: SSID='%s' ch=%u", ssid, cfg.ap.channel);
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_AP);
    return 0;
}

/* APSTOP-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
static int wrap_ap_stop(void)
{
    /* Same: mode switch (APSTA->STA) disrupts the server link briefly. */
    msg_suppress_for_mode_switch();
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) {
        /* The AP is still up: say so, and keep the resource bit that records it. */
        ESP_LOGE(TAG, "ap_stop: switch back to STA mode failed: %s", esp_err_to_name(err));
        return -1;
    }
    ESP_LOGI(TAG, "ap_stop: reverted to STA mode");
    espm_registry_resource_clear(xTaskGetCurrentTaskHandle(), ESPM_RES_AP);
    return 0;
}
/* APSTOP-CORE-END */

static int wrap_ap_get_clients(void *buf, uint16_t *count)
{
    if (!buf || !count) return -1;

    wifi_sta_list_t sta;
    esp_err_t err = esp_wifi_ap_get_sta_list(&sta);
    if (err != ESP_OK) { *count = 0; return -1; }

    uint16_t n = (sta.num < *count) ? (uint16_t)sta.num : *count;
    espm_sta_record_t *out = (espm_sta_record_t *)buf;

    for (uint16_t i = 0; i < n; i++) {
        memcpy(out[i].mac, sta.sta[i].mac, 6);
        out[i].ip = 0; /* ARP lookup not done here; module can call get_arp_mac */
    }
    *count = n;
    return 0;
}

/* ── BLE wrappers ──────────────────────────────────── */

#ifdef CONFIG_BT_NIMBLE_ENABLED

/* Shared scan state - written from NimBLE host task, read after completion */
#define BLE_MAX_DEVS  32
static SemaphoreHandle_t s_ble_scan_sem   = NULL;
static espm_ble_device_t s_ble_buf[BLE_MAX_DEVS];
static uint16_t          s_ble_count;

/* Parse local name from raw advertisement data */
#include "espm_adv_parse.inc"

static int ble_scan_event_cb(struct ble_gap_event *ev, void *arg)
{
    (void)arg;

    if (ev->type == BLE_GAP_EVENT_DISC_COMPLETE) {
        if (s_ble_scan_sem) xSemaphoreGive(s_ble_scan_sem);
        return 0;
    }
    if (ev->type != BLE_GAP_EVENT_DISC) return 0;

    struct ble_gap_disc_desc *d = &ev->disc;

    /* Dedup - update RSSI if stronger */
    for (uint16_t i = 0; i < s_ble_count; i++) {
        if (memcmp(s_ble_buf[i].addr, d->addr.val, 6) == 0) {
            if (d->rssi > s_ble_buf[i].rssi) s_ble_buf[i].rssi = d->rssi;
            return 0;
        }
    }
    if (s_ble_count >= BLE_MAX_DEVS) return 0;

    espm_ble_device_t *r = &s_ble_buf[s_ble_count];
    memset(r, 0, sizeof(*r));
    memcpy(r->addr, d->addr.val, 6);
    r->addr_type = d->addr.type;
    r->rssi      = (int8_t)d->rssi;
    r->mfr_id    = 0xFFFF;

    if (d->length_data > 0 && d->data) {
        adv_parse_name(d->data, d->length_data, r->name, sizeof(r->name));
        adv_parse_mfr(d->data, d->length_data,
                      &r->mfr_id, r->mfr_data, &r->mfr_len);
    }
    s_ble_count++;
    return 0;
}

/* True between ble_controller_init and the controller's teardown. Every BLE wrapper that reaches NimBLE tests it first: with the host stack
 * down, the call lands on mutexes and state that do not exist. */
static bool s_ble_ctrl_up = false;

/* BLESCAN-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
/* How long past the requested duration the scan may run before it counts as never completed. */
#define ESPM_BLE_SCAN_MARGIN_MS 1500
static int wrap_ble_scan(uint32_t duration_ms, void *results, uint16_t *count)
{
    if (!s_ble_ctrl_up) return -1;
    if (!results || !count) return -1;

    if (!s_ble_scan_sem) {
        s_ble_scan_sem = xSemaphoreCreateBinary();
        if (!s_ble_scan_sem) return -1;
    }

    s_ble_count = 0;

    struct ble_gap_disc_params p;
    memset(&p, 0, sizeof(p));
    p.itvl             = 160;   /* 100 ms */
    p.window           = 160;
    p.passive          = 1;
    p.filter_duplicates = 0;

    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, (int32_t)duration_ms,
                           &p, ble_scan_event_cb, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_gap_disc: %d", rc);
        return -1;
    }

    /* Wait for DISC_COMPLETE event (duration plus ESPM_BLE_SCAN_MARGIN_MS) */
    if (xSemaphoreTake(s_ble_scan_sem,
                       pdMS_TO_TICKS(duration_ms + ESPM_BLE_SCAN_MARGIN_MS)) != pdTRUE) {
        /* The stack never reported the end of the scan. Stop the discovery so its callback no longer
         * writes into s_ble_buf, drop a completion that raced in, and report the timeout rather than
         * a scan that did not finish. */
        ble_gap_disc_cancel();
        xSemaphoreTake(s_ble_scan_sem, 0);
        *count = 0;
        ESP_LOGW(TAG, "ble_scan: no completion event after %u ms, discovery cancelled",
                 (unsigned)(duration_ms + ESPM_BLE_SCAN_MARGIN_MS));
        return -ETIMEDOUT;
    }

    uint16_t n = (s_ble_count < *count) ? s_ble_count : *count;
    memcpy(results, s_ble_buf, n * sizeof(espm_ble_device_t));
    *count = n;
    return 0;
}
/* BLESCAN-CORE-END */

static int wrap_ble_adv_start(const uint8_t *data, uint8_t len,
                               uint16_t itvl_ms, const uint8_t *addr)
{
    if (!s_ble_ctrl_up) return -1;
    ble_gap_adv_stop();

    /* Set random address */
    ble_addr_t rnd;
    rnd.type = BLE_ADDR_RANDOM;
    if (addr) {
        memcpy(rnd.val, addr, 6);
    } else {
        esp_fill_random(rnd.val, 6);
        rnd.val[5] |= 0xC0;   /* static random: top 2 bits = 1 */
        rnd.val[0] &= 0xFE;   /* clear multicast bit           */
    }
    ble_gap_set_prefered_default_le_phy(BLE_GAP_LE_PHY_1M_MASK,
                                        BLE_GAP_LE_PHY_1M_MASK);
    ble_hs_id_set_rnd(rnd.val);

    if (ble_gap_adv_set_data(data, (int)len) != 0) return -1;

    /* Convert ms → 0.625 ms units */
    uint16_t itvl = (uint16_t)((uint32_t)itvl_ms * 8u / 5u);
    if (itvl < 32u)    itvl = 32u;     /* 20 ms minimum  */
    if (itvl > 0x4000) itvl = 0x4000;

    struct ble_gap_adv_params params;
    memset(&params, 0, sizeof(params));
    params.conn_mode = BLE_GAP_CONN_MODE_NON;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    params.itvl_min  = itvl;
    params.itvl_max  = itvl;

    int rc = ble_gap_adv_start(BLE_OWN_ADDR_RANDOM, NULL,
                                BLE_HS_FOREVER, &params, NULL, NULL);
    return (rc == 0 || rc == BLE_HS_EALREADY) ? 0 : -1;
}

static int wrap_ble_adv_stop(void)
{
    if (!s_ble_ctrl_up) return -1;
    ble_gap_adv_stop();
    return 0;
}

/* ── BLE controller lifecycle ─────────────────────────── */

#include "nimble/nimble_port_freertos.h"

#if defined(CONFIG_IDF_TARGET_ESP32)
#include "esp_nimble_hci.h"
#define BLE_LEGACY_INIT 1
#else
#define BLE_LEGACY_INIT 0
#endif

static SemaphoreHandle_t  s_ble_sync_sem = NULL;

static void ble_on_sync(void)
{
    if (s_ble_sync_sem) xSemaphoreGive(s_ble_sync_sem);
}

static void ble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static int wrap_ble_controller_init(void)
{
    if (s_ble_ctrl_up) return 0;

    if (!s_ble_sync_sem)
        s_ble_sync_sem = xSemaphoreCreateBinary();

#if BLE_LEGACY_INIT
    {
        esp_err_t _hci = esp_nimble_hci_init();
        if (_hci != ESP_OK) return -1;
    }
    nimble_port_init();
#else
    {
        esp_err_t _np = nimble_port_init();
        if (_np != ESP_OK) return -1;
    }
#endif

    ble_hs_cfg.sync_cb  = ble_on_sync;
    ble_hs_cfg.reset_cb = NULL;
    nimble_port_freertos_init(ble_host_task);

    if (xSemaphoreTake(s_ble_sync_sem, pdMS_TO_TICKS(5000)) != pdTRUE) {
        ESP_LOGE("ESPM_BLE", "BLE host sync timeout");
        nimble_port_stop();
        nimble_port_deinit();
#if BLE_LEGACY_INIT
        esp_nimble_hci_deinit();
#endif
        return -1;
    }

    s_ble_ctrl_up = true;
    ESP_LOGI("ESPM_BLE", "BLE controller + NimBLE host up");
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_BLE);
    return 0;
}

/* Pure teardown, no registry interaction - see espm_syscall.h. Callable by the
 * registry's resource auto-cleanup, which clears the flag itself. */
void espm_ble_force_shutdown(void)
{
    if (!s_ble_ctrl_up) return;
    /* Flip the flag BEFORE tearing down, not after: the BLE wrappers that reach
     * NimBLE gate on it, so a concurrent caller that reaches its `if (!s_ble_ctrl_up)` guard
     * now bails out instead of descending into a host stack we are mid-deinit.
     * Belt-and-suspenders: the registry only calls this once every module task
     * has already left (see espm_registry_unload), so no module task should be
     * inside NimBLE here in the first place. */
    s_ble_ctrl_up = false;
    nimble_port_stop();
    nimble_port_deinit();
#if BLE_LEGACY_INIT
    esp_nimble_hci_deinit();
#endif
}

static void wrap_ble_controller_deinit(void)
{
    if (!s_ble_ctrl_up) return;
    espm_ble_force_shutdown();
    espm_registry_resource_clear(xTaskGetCurrentTaskHandle(), ESPM_RES_BLE);
}

static int wrap_ble_set_addr(const uint8_t addr[6])
{
    if (!s_ble_ctrl_up) return -1;
    return (ble_hs_id_set_rnd(addr) == 0) ? 0 : -1;   /* 0 or -1, like the other BLE entries, not a raw NimBLE code */
}

/* ── GATT client ────────────────────────────────────────────────────────────
 *
 * The six GATT entries have been declared in espm_sys_t from the start and were
 * advertised as "GATT client" in the documentation, but were never
 * implemented: they pointed at stubs that refuse the call.
 *
 * NimBLE is callback-driven and asynchronous, the ABI is synchronous. Each
 * operation therefore follows the same pattern as wrap_ble_scan: arm a
 * semaphore, start the NimBLE call, wait with a timeout, and let the callback
 * fill a static context.
 *
 * ONE GATT operation at a time. A mutex serializes the calls: a module that
 * starts two operations in parallel will see the second one wait instead of
 * corrupting the context of the first. This is the deliberate trade-off of a
 * static context, which avoids allocating on a path that may be called from
 * a potentially faulty module.
 */

#define ESPM_GATT_TIMEOUT_MS   10000   /* discovery, read, write */
#define ESPM_GATT_CONN_MS       8000   /* connection establishment */

/* GATT-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
typedef struct {
    SemaphoreHandle_t  done;        /* signaled by the callback          */
    SemaphoreHandle_t  lock;        /* serializes operations             */
    SemaphoreHandle_t  cbl;         /* held by a callback while it touches out / rbuf, and by the module while it withdraws them */
    volatile uint32_t  gen;         /* names the operation in flight; a callback of another one is ignored */
    volatile int       status;      /* 0 = ok, <0 = NimBLE error         */
    volatile uint16_t  conn_handle;

    void              *out;         /* array supplied by the caller      */
    volatile uint16_t  cap;         /* capacity of that array            */
    volatile uint16_t  n;           /* elements written                  */

    uint8_t           *rbuf;        /* caller's read buffer              */
    volatile size_t    rcap;
    volatile size_t    rlen;

    volatile uint32_t  op_timeout_ms; /* set via ble_gatt_set_timeout    */
} espm_gatt_ctx_t;

/*
 * Notification ring. Subscribing is useless without collection, and the ABI
 * is synchronous: the callback deposits here, the module fetches with
 * ble_gatt_notify_poll().
 *
 * Four slots. Beyond that the oldest entry is lost and the counter goes up:
 * better to lose and say so than to block the BLE stack inside a callback.
 * A device that pushes faster than the module consumes is information in
 * itself.
 */
#define ESPM_NOTIF_SLOTS   4
#define ESPM_NOTIF_MAX     64

typedef struct {
    uint16_t val_handle;
    uint16_t len;
    uint8_t  data[ESPM_NOTIF_MAX];
} espm_notif_t;

static espm_notif_t      s_notif[ESPM_NOTIF_SLOTS];
static uint8_t           s_notif_head;     /* next slot to write */
static uint8_t           s_notif_tail;     /* next slot to read  */
static volatile uint32_t s_notif_dropped;
static SemaphoreHandle_t s_notif_sem;      /* counts the entries in the ring: one give per entry kept, one take per entry read */
static portMUX_TYPE      s_notif_mux = portMUX_INITIALIZER_UNLOCKED;   /* head, tail and the slots: the host task writes, the module task reads */

static espm_gatt_ctx_t s_gatt = { 0 };

static bool gatt_ctx_init(void)
{
    if (!s_gatt.done) {
        s_gatt.done = xSemaphoreCreateBinary();
        if (!s_gatt.done) return false;
    }
    if (!s_gatt.lock) {
        s_gatt.lock = xSemaphoreCreateMutex();
        if (!s_gatt.lock) return false;
    }
    if (!s_gatt.cbl) {
        s_gatt.cbl = xSemaphoreCreateMutex();
        if (!s_gatt.cbl) return false;
    }
    if (!s_notif_sem) {
        s_notif_sem = xSemaphoreCreateCounting(ESPM_NOTIF_SLOTS, 0);
        if (!s_notif_sem) return false;
    }
    if (s_gatt.op_timeout_ms == 0) s_gatt.op_timeout_ms = ESPM_GATT_TIMEOUT_MS;
    return true;
}

/* Deposit one notification. The ring keeps ESPM_NOTIF_SLOTS - 1 entries (one slot stays empty to tell full from empty). When it is full the OLDEST
 * entry is dropped and counted, and the semaphore is NOT given: it still counts the entries the ring holds, which has not changed. */
static void notif_push(uint16_t val_handle, const uint8_t *data, uint16_t n)
{
    bool dropped = false;

    if (n > ESPM_NOTIF_MAX) n = ESPM_NOTIF_MAX;
    portENTER_CRITICAL(&s_notif_mux);
    uint8_t next = (uint8_t)((s_notif_head + 1) % ESPM_NOTIF_SLOTS);
    if (next == s_notif_tail) {
        s_notif_tail = (uint8_t)((s_notif_tail + 1) % ESPM_NOTIF_SLOTS);
        s_notif_dropped++;
        dropped = true;
    }
    espm_notif_t *slot = &s_notif[s_notif_head];
    slot->val_handle = val_handle;
    slot->len = n;
    if (n) memcpy(slot->data, data, n);
    s_notif_head = next;
    portEXIT_CRITICAL(&s_notif_mux);
    if (!dropped) xSemaphoreGive(s_notif_sem);
}

/* Take the oldest entry out of the ring (after the semaphore has been taken). False when the ring is empty, which the semaphore rules out. */
static bool notif_pop(uint16_t *val_handle, void *buf, size_t *len)
{
    bool have = false;

    portENTER_CRITICAL(&s_notif_mux);
    if (s_notif_tail != s_notif_head) {
        espm_notif_t *slot = &s_notif[s_notif_tail];
        size_t take = (slot->len > *len) ? *len : slot->len;
        memcpy(buf, slot->data, take);
        *val_handle = slot->val_handle;
        *len = take;
        s_notif_tail = (uint8_t)((s_notif_tail + 1) % ESPM_NOTIF_SLOTS);
        have = true;
    }
    portEXIT_CRITICAL(&s_notif_mux);
    return have;
}

/* A GATT operation is named by s_gatt.gen. Its callbacks carry that number as their argument and write into the caller's buffer only while it is
 * still current; the module closes the operation (new number, buffers withdrawn) before it returns, whether the answer came or the wait timed out.
 * A late answer from NimBLE therefore lands on nothing: not on a NULL array, not on the stack frame of a caller that has gone, not on the next
 * operation. The procedure itself cannot be cancelled in NimBLE; it ends on its own, and an operation started on that connection meanwhile is
 * refused by the stack as busy. */
static uint32_t gatt_op_open(void)
{
    xSemaphoreTake(s_gatt.cbl, portMAX_DELAY);
    uint32_t g = ++s_gatt.gen;
    xSemaphoreGive(s_gatt.cbl);
    return g;
}

/* Withdraw the caller's buffers, retire the number, and hand back how many elements were written. */
static uint16_t gatt_op_close(void)
{
    xSemaphoreTake(s_gatt.cbl, portMAX_DELAY);
    uint16_t n = s_gatt.n;
    s_gatt.out  = NULL;
    s_gatt.cap  = 0;
    s_gatt.rbuf = NULL;
    s_gatt.rcap = 0;
    s_gatt.gen++;
    xSemaphoreGive(s_gatt.cbl);
    return n;
}

/* In a callback: true, holding cbl, when the callback belongs to the operation in flight; false (nothing held) when it is a late one. */
static bool gatt_cb_enter(void *arg)
{
    xSemaphoreTake(s_gatt.cbl, portMAX_DELAY);
    if ((uint32_t)(uintptr_t)arg == s_gatt.gen) return true;
    xSemaphoreGive(s_gatt.cbl);
    return false;
}

static void gatt_cb_leave(void)
{
    xSemaphoreGive(s_gatt.cbl);
}
/* GATT-CORE-END */

/*
 * Translate a NimBLE status into an ABI return value.
 *
 * BLE_HS_ATT_ERR() extracts the ATT code when the target returned one. That
 * value carries the useful information: Write Not Permitted, Invalid
 * Attribute Value Length, Insufficient Authentication. It is returned
 * negated. Otherwise the failure is local and -1 is returned.
 */
static int gatt_ret(int status)
{
    if (status == 0) return 0;
    int att = BLE_HS_ATT_ERR(status);
    return att ? -att : -1;
}

/*
 * Copy a NimBLE UUID into the flat 16 bytes of the ABI.
 *
 * ble_uuid_flat() and ble_uuid_length() exist in NimBLE but are not exposed
 * by host/ble_uuid.h: they live in private headers. The UUID is therefore
 * flattened by hand from the public union, little-endian, the way the BLE
 * protocol itself does it.
 */
static void gatt_copy_uuid(const ble_uuid_t *src, uint8_t dst[16], uint8_t *len)
{
    memset(dst, 0, 16);
    if (!src) { *len = 0; return; }

    switch (src->type) {
    case BLE_UUID_TYPE_16: {
        uint16_t v = ((const ble_uuid16_t *)src)->value;
        dst[0] = (uint8_t)(v & 0xFF);
        dst[1] = (uint8_t)(v >> 8);
        *len = 2;
        break;
    }
    case BLE_UUID_TYPE_32: {
        uint32_t v = ((const ble_uuid32_t *)src)->value;
        dst[0] = (uint8_t)(v & 0xFF);
        dst[1] = (uint8_t)((v >> 8) & 0xFF);
        dst[2] = (uint8_t)((v >> 16) & 0xFF);
        dst[3] = (uint8_t)((v >> 24) & 0xFF);
        *len = 4;
        break;
    }
    case BLE_UUID_TYPE_128:
        memcpy(dst, ((const ble_uuid128_t *)src)->value, 16);
        *len = 16;
        break;
    default:
        *len = 0;
        break;
    }
}

/* ── callbacks NimBLE ─────────────────────────────────────────────────── */

static int gatt_gap_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        s_gatt.status = event->connect.status;
        if (event->connect.status == 0)
            s_gatt.conn_handle = event->connect.conn_handle;
        xSemaphoreGive(s_gatt.done);
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        /*
         * Signal it, which matters when stress-testing a target: when a
         * device drops mid-operation we want to learn it immediately, not
         * when the timeout expires. An abrupt disconnect IS the symptom
         * being looked for; waiting ten seconds for it makes the
         * measurement impractical at scale.
         */
        s_gatt.status      = BLE_HS_ENOTCONN;
        s_gatt.conn_handle = 0xFFFF;
        xSemaphoreGive(s_gatt.done);
        break;

    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint8_t tmp[ESPM_NOTIF_MAX];
        uint16_t n = OS_MBUF_PKTLEN(event->notify_rx.om);
        if (n > ESPM_NOTIF_MAX) n = ESPM_NOTIF_MAX;
        if (n && ble_hs_mbuf_to_flat(event->notify_rx.om, tmp, n, NULL) != 0) n = 0;
        notif_push(event->notify_rx.attr_handle, tmp, n);
        break;
    }
    default:
        break;
    }
    return 0;
}

static int gatt_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                       const struct ble_gatt_svc *service, void *arg)
{
    (void)conn_handle;
    if (!gatt_cb_enter(arg)) return 0;      /* a late answer to an operation the module has left */

    if (error && error->status == BLE_HS_EDONE) {
        s_gatt.status = 0;
        xSemaphoreGive(s_gatt.done);
        gatt_cb_leave();
        return 0;
    }
    if (error && error->status != 0) {
        s_gatt.status = -error->status;
        xSemaphoreGive(s_gatt.done);
        gatt_cb_leave();
        return 0;
    }
    if (service && s_gatt.out && s_gatt.n < s_gatt.cap) {
        espm_ble_service_t *dst = &((espm_ble_service_t *)s_gatt.out)[s_gatt.n];
        memset(dst, 0, sizeof(*dst));
        dst->start_handle = service->start_handle;
        dst->end_handle   = service->end_handle;
        gatt_copy_uuid(&service->uuid.u, dst->uuid, &dst->uuid_len);
        s_gatt.n++;
    }
    gatt_cb_leave();
    return 0;
}

static int gatt_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                       const struct ble_gatt_chr *chr, void *arg)
{
    (void)conn_handle;
    if (!gatt_cb_enter(arg)) return 0;      /* a late answer to an operation the module has left */

    if (error && error->status == BLE_HS_EDONE) {
        s_gatt.status = 0;
        xSemaphoreGive(s_gatt.done);
        gatt_cb_leave();
        return 0;
    }
    if (error && error->status != 0) {
        s_gatt.status = -error->status;
        xSemaphoreGive(s_gatt.done);
        gatt_cb_leave();
        return 0;
    }
    if (chr && s_gatt.out && s_gatt.n < s_gatt.cap) {
        espm_ble_char_t *dst = &((espm_ble_char_t *)s_gatt.out)[s_gatt.n];
        memset(dst, 0, sizeof(*dst));
        dst->def_handle = chr->def_handle;
        dst->val_handle = chr->val_handle;
        dst->properties = chr->properties;
        gatt_copy_uuid(&chr->uuid.u, dst->uuid, &dst->uuid_len);
        s_gatt.n++;
    }
    gatt_cb_leave();
    return 0;
}

static int gatt_read_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg)
{
    (void)conn_handle;
    if (!gatt_cb_enter(arg)) return 0;      /* a late answer to an operation the module has left */

    s_gatt.status = (error && error->status != 0) ? -error->status : 0;
    if (s_gatt.status == 0 && attr && attr->om && s_gatt.rbuf) {
        uint16_t avail = OS_MBUF_PKTLEN(attr->om);
        uint16_t take  = (avail > s_gatt.rcap) ? (uint16_t)s_gatt.rcap : avail;
        if (take && ble_hs_mbuf_to_flat(attr->om, s_gatt.rbuf, take, NULL) == 0)
            s_gatt.rlen = take;
        else
            s_gatt.rlen = 0;
    }
    xSemaphoreGive(s_gatt.done);
    gatt_cb_leave();
    return 0;
}

static int gatt_write_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                         struct ble_gatt_attr *attr, void *arg)
{
    (void)conn_handle; (void)attr;
    if (!gatt_cb_enter(arg)) return 0;      /* a late answer to an operation the module has left */
    s_gatt.status = (error && error->status != 0) ? -error->status : 0;
    xSemaphoreGive(s_gatt.done);
    gatt_cb_leave();
    return 0;
}

/* ── implementations ──────────────────────────────────────────────────── */

static int wrap_ble_connect(const uint8_t addr[6], uint8_t addr_type,
                            uint32_t timeout_ms)
{
    if (!s_ble_ctrl_up) return -1;   /* GATT requires an initialised controller */
    if (!addr || !gatt_ctx_init()) return -1;
    if (xSemaphoreTake(s_gatt.lock, pdMS_TO_TICKS(2000)) != pdTRUE) return -1;

    ble_addr_t peer;
    peer.type = (addr_type == ESPM_BLE_ADDR_RANDOM) ? BLE_ADDR_RANDOM
                                                    : BLE_ADDR_PUBLIC;
    memcpy(peer.val, addr, 6);

    /* A running scan prevents any connection: NimBLE refuses with EBUSY. */
    ble_gap_disc_cancel();

    s_gatt.status      = -1;
    s_gatt.conn_handle = 0xFFFF;
    xSemaphoreTake(s_gatt.done, 0);   /* flush a stale signal */

    uint32_t to = timeout_ms ? timeout_ms : ESPM_GATT_CONN_MS;
    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &peer, (int32_t)to,
                             NULL, gatt_gap_cb, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_gap_connect: %d", rc);
        xSemaphoreGive(s_gatt.lock);
        return -1;
    }

    int ret = -1;
    if (xSemaphoreTake(s_gatt.done, pdMS_TO_TICKS(to + 1000)) == pdTRUE
        && s_gatt.status == 0) {
        ret = (int)s_gatt.conn_handle;
    } else {
        ble_gap_conn_cancel();
    }
    xSemaphoreGive(s_gatt.lock);
    return ret;
}

static int wrap_ble_disconnect(uint16_t conn_handle)
{
    if (!s_ble_ctrl_up) return -1;   /* GATT requires an initialised controller */
    int rc = ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    return (rc == 0) ? 0 : -1;
}

/* Common body of both discoveries: arm, start, wait, return the count. */
static int gatt_discover_common(void *out, uint16_t *count,
                                int (*start)(void *arg), void *arg)
{
    if (!out || !count || *count == 0 || !gatt_ctx_init()) return -1;
    if (xSemaphoreTake(s_gatt.lock, pdMS_TO_TICKS(2000)) != pdTRUE) return -1;

    (void)gatt_op_open();                 /* invalidates anything still in flight before the buffers are published */
    xSemaphoreTake(s_gatt.cbl, portMAX_DELAY);
    s_gatt.out    = out;
    s_gatt.cap    = *count;
    s_gatt.n      = 0;
    s_gatt.status = -1;
    xSemaphoreGive(s_gatt.cbl);
    xSemaphoreTake(s_gatt.done, 0);

    int rc = start(arg);
    if (rc != 0) {
        (void)gatt_op_close();
        *count = 0;
        xSemaphoreGive(s_gatt.lock);
        return -1;
    }

    int ret = -1;
    if (xSemaphoreTake(s_gatt.done, espm_ms_to_ticks(s_gatt.op_timeout_ms)) == pdTRUE) {
        ret = gatt_ret(s_gatt.status);
    }
    /* Even on failure return what was collected: a partial discovery is
     * better than an empty array, and the caller sees the error code. */
    *count = gatt_op_close();
    xSemaphoreGive(s_gatt.lock);
    return ret;
}

static uint16_t s_disc_conn;
static uint16_t s_disc_start;
static uint16_t s_disc_end;

static int start_disc_svcs(void *arg)
{
    (void)arg;
    return ble_gattc_disc_all_svcs(s_disc_conn, gatt_svc_cb, (void *)(uintptr_t)s_gatt.gen);
}

static int start_disc_chrs(void *arg)
{
    (void)arg;
    return ble_gattc_disc_all_chrs(s_disc_conn, s_disc_start, s_disc_end,
                                   gatt_chr_cb, (void *)(uintptr_t)s_gatt.gen);
}

static int wrap_ble_gatt_discover(uint16_t conn_handle, void *services,
                                  uint16_t *count)
{
    if (!s_ble_ctrl_up) return -1;   /* GATT requires an initialised controller */
    s_disc_conn = conn_handle;
    return gatt_discover_common(services, count, start_disc_svcs, NULL);
}

static int wrap_ble_gatt_chars(uint16_t conn_handle, uint16_t start_handle,
                               uint16_t end_handle, void *chars, uint16_t *count)
{
    if (!s_ble_ctrl_up) return -1;   /* GATT requires an initialised controller */
    s_disc_conn  = conn_handle;
    s_disc_start = start_handle;
    s_disc_end   = end_handle;
    return gatt_discover_common(chars, count, start_disc_chrs, NULL);
}

static int wrap_ble_gatt_read(uint16_t conn_handle, uint16_t val_handle,
                              void *buf, size_t *len)
{
    if (!s_ble_ctrl_up) return -1;   /* GATT requires an initialised controller */
    if (!buf || !len || *len == 0 || !gatt_ctx_init()) return -1;
    if (xSemaphoreTake(s_gatt.lock, pdMS_TO_TICKS(2000)) != pdTRUE) return -1;

    (void)gatt_op_open();
    xSemaphoreTake(s_gatt.cbl, portMAX_DELAY);
    s_gatt.rbuf   = (uint8_t *)buf;
    s_gatt.rcap   = *len;
    s_gatt.rlen   = 0;
    s_gatt.status = -1;
    xSemaphoreGive(s_gatt.cbl);
    xSemaphoreTake(s_gatt.done, 0);

    int rc = ble_gattc_read(conn_handle, val_handle, gatt_read_cb, (void *)(uintptr_t)s_gatt.gen);
    if (rc != 0) {
        (void)gatt_op_close();
        *len = 0;
        xSemaphoreGive(s_gatt.lock);
        return -1;
    }

    int ret = -1;
    if (xSemaphoreTake(s_gatt.done, espm_ms_to_ticks(s_gatt.op_timeout_ms)) == pdTRUE) {
        ret = gatt_ret(s_gatt.status);
    }
    xSemaphoreTake(s_gatt.cbl, portMAX_DELAY);
    *len = s_gatt.rlen;                    /* read with the callback shut out, before the buffer is withdrawn */
    xSemaphoreGive(s_gatt.cbl);
    (void)gatt_op_close();
    xSemaphoreGive(s_gatt.lock);
    return ret;
}

static int wrap_ble_gatt_write(uint16_t conn_handle, uint16_t val_handle,
                               const void *data, size_t len)
{
    if (!s_ble_ctrl_up) return -1;   /* GATT requires an initialised controller */
    if (!data || len == 0 || len > 512 || !gatt_ctx_init()) return -1;
    if (xSemaphoreTake(s_gatt.lock, pdMS_TO_TICKS(2000)) != pdTRUE) return -1;

    (void)gatt_op_open();
    s_gatt.status = -1;
    xSemaphoreTake(s_gatt.done, 0);

    int rc = ble_gattc_write_flat(conn_handle, val_handle, data, (uint16_t)len,
                                  gatt_write_cb, (void *)(uintptr_t)s_gatt.gen);
    if (rc != 0) {
        (void)gatt_op_close();
        xSemaphoreGive(s_gatt.lock);
        return -1;
    }

    int ret = -1;
    if (xSemaphoreTake(s_gatt.done, espm_ms_to_ticks(s_gatt.op_timeout_ms)) == pdTRUE) {
        ret = gatt_ret(s_gatt.status);
    }
    (void)gatt_op_close();
    xSemaphoreGive(s_gatt.lock);
    return ret;
}

/* ── GATT client ───────────────────────────────────────────────────── */

static int wrap_ble_gatt_subscribe(uint16_t conn_handle, uint16_t cccd_handle,
                                   uint8_t notify, uint8_t indicate)
{
    if (!s_ble_ctrl_up) return -1;   /* GATT requires an initialised controller */
    if (!gatt_ctx_init()) return -1;
    if (xSemaphoreTake(s_gatt.lock, pdMS_TO_TICKS(2000)) != pdTRUE) return -1;

    /* The CCCD is a 2-byte little-endian descriptor:
     * bit 0 = notifications, bit 1 = indications. Zero unsubscribes. */
    uint16_t v = (uint16_t)((notify ? 0x0001 : 0) | (indicate ? 0x0002 : 0));
    uint8_t  val[2] = { (uint8_t)(v & 0xFF), (uint8_t)(v >> 8) };

    (void)gatt_op_open();
    s_gatt.status = -1;
    xSemaphoreTake(s_gatt.done, 0);

    int rc = ble_gattc_write_flat(conn_handle, cccd_handle, val, sizeof(val),
                                  gatt_write_cb, (void *)(uintptr_t)s_gatt.gen);
    if (rc != 0) { (void)gatt_op_close(); xSemaphoreGive(s_gatt.lock); return -1; }

    int ret = -1;
    if (xSemaphoreTake(s_gatt.done, espm_ms_to_ticks(s_gatt.op_timeout_ms)) == pdTRUE) {
        ret = gatt_ret(s_gatt.status);
    }
    (void)gatt_op_close();
    xSemaphoreGive(s_gatt.lock);
    return ret;
}

static int wrap_ble_gatt_notify_poll(uint16_t *val_handle, void *buf,
                                     size_t *len, uint32_t timeout_ms)
{
    if (!val_handle || !buf || !len || *len == 0) return -1;
    if (!gatt_ctx_init()) return -1;

    if (xSemaphoreTake(s_notif_sem, espm_ms_to_ticks(timeout_ms)) != pdTRUE) {
        *len = 0;
        return -1;                       /* nothing arrived within the timeout */
    }

    if (!notif_pop(val_handle, buf, len)) { *len = 0; return -1; }
    return 0;
}

static int wrap_ble_gatt_set_timeout(uint32_t ms)
{
    if (!gatt_ctx_init()) return -1;
    s_gatt.op_timeout_ms = ms ? ms : ESPM_GATT_TIMEOUT_MS;
    return 0;
}

#endif /* CONFIG_BT_NIMBLE_ENABLED */

/* ── WiFi offensive wrappers ───────────────────────── */

static int wrap_wifi_connect(const char *ssid, const char *pass)
{
    if (!ssid || !ssid[0]) return -1;

    wifi_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    strlcpy((char *)cfg.sta.ssid, ssid, sizeof(cfg.sta.ssid));
    if (pass && pass[0])
        strlcpy((char *)cfg.sta.password, pass, sizeof(cfg.sta.password));

    if (esp_wifi_set_config(WIFI_IF_STA, &cfg) != ESP_OK) return -1;

    /*
     * Non-blocking - returns immediately. Poll get_local_ip() to confirm
     * the association and DHCP lease completed.
     */
    esp_err_t err = esp_wifi_connect();
    return (err == ESP_OK || err == ESP_ERR_WIFI_CONN) ? 0 : -1;
}

static int wrap_wifi_disconnect(void)
{
    return (esp_wifi_disconnect() == ESP_OK) ? 0 : -1;
}

static int wrap_wifi_80211_tx(const void *buf, int len, bool en_sys_seq)
{
    /* Try AP interface first (APSTA mode), fall back to STA */
    esp_err_t err = esp_wifi_80211_tx(WIFI_IF_AP, buf, len, en_sys_seq);
    if (err != ESP_OK)
        err = esp_wifi_80211_tx(WIFI_IF_STA, buf, len, en_sys_seq);
    return (err == ESP_OK) ? 0 : -1;
}

static int wrap_wifi_set_channel(uint8_t channel, uint8_t ht_mode)
{
    esp_err_t err = esp_wifi_set_channel(channel, (wifi_second_chan_t)ht_mode);
    return (err == ESP_OK) ? 0 : -1;
}

static int wrap_wifi_set_mac(const uint8_t mac[6])
{
    esp_err_t err = esp_wifi_set_mac(WIFI_IF_STA, mac);
    return (err == ESP_OK) ? 0 : -1;
}

/* ── TCP server wrappers ───────────────────────────── */

static int wrap_sock_listen(int fd, int backlog)
{
    return listen(fd, backlog);
}

static int wrap_sock_accept(int fd, void *addr, uint32_t *addrlen)
{
    socklen_t sl = (addr && addrlen) ? (socklen_t)*addrlen : 0;
    int cfd = accept(fd,
                     addr ? (struct sockaddr *)addr : NULL,
                     (addr && addrlen) ? &sl : NULL);
    if (addr && addrlen && cfd >= 0) *addrlen = (uint32_t)sl;
    if (cfd >= 0) (void)espm_own_add(ESPM_OWN_SOCK, cfd);
    return cfd;
}

/* ── NAPT ──────────────────────────────────────────── */

static void wrap_napt_enable(uint32_t ip_host, int enable)
{
#if defined(CONFIG_LWIP_IP_FORWARD) && defined(CONFIG_LWIP_IPV4_NAPT)
    ip_napt_enable(lwip_htonl(ip_host), enable);
#else
    (void)ip_host; (void)enable;
    ESP_LOGW(TAG, "napt_enable: CONFIG_LWIP_IP_FORWARD/NAPT not enabled");
#endif
}

/* ── Promiscuous sniffer ───────────────────────────── */

/* PROMISC-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#define PROMISC_SLOTS      16
#define PROMISC_SLOT_SIZE  128

static struct {
    uint8_t         data[PROMISC_SLOTS][PROMISC_SLOT_SIZE];
    uint8_t         len[PROMISC_SLOTS];
    volatile int    head;
    volatile int    tail;
    volatile int    active;
} s_promisc_ring;

static void s_promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (!s_promisc_ring.active) return;
    if (type != WIFI_PKT_DATA)  return;

    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    int plen = (int)pkt->rx_ctrl.sig_len;
    if (plen <= 0) return;

    int next = (s_promisc_ring.head + 1) % PROMISC_SLOTS;
    if (next == s_promisc_ring.tail) return;  /* ring full - drop */

    if (plen > PROMISC_SLOT_SIZE) plen = PROMISC_SLOT_SIZE;
    memcpy(s_promisc_ring.data[s_promisc_ring.head], pkt->payload, (size_t)plen);
    s_promisc_ring.len[s_promisc_ring.head] = (uint8_t)plen;
    __asm__ volatile ("" ::: "memory");   /* compiler barrier before advancing head */
    s_promisc_ring.head = next;
}

static int wrap_promisc_start(void)
{
    memset(&s_promisc_ring, 0, sizeof(s_promisc_ring));
    /* The receive callback first: promiscuous mode without it would run with nowhere to deliver. */
    if (esp_wifi_set_promiscuous_rx_cb(s_promisc_cb) != ESP_OK) return -1;
    s_promisc_ring.active = 1;
    if (esp_wifi_set_promiscuous(true) != ESP_OK) {
        s_promisc_ring.active = 0;
        return -1;
    }
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_PROMISC);
    return 0;
}

static int wrap_promisc_stop(void)
{
    s_promisc_ring.active = 0;
    int ret = (esp_wifi_set_promiscuous(false) == ESP_OK) ? 0 : -1;
    espm_registry_resource_clear(xTaskGetCurrentTaskHandle(), ESPM_RES_PROMISC);
    return ret;
}
/* PROMISC-CORE-END */

static int wrap_promisc_read(void *buf, int max_len)
{
    if (!buf || max_len <= 0) return -1;
    if (s_promisc_ring.tail == s_promisc_ring.head) return -1;
    int slot = s_promisc_ring.tail;
    int len  = (int)s_promisc_ring.len[slot];
    if (len > max_len) len = max_len;
    memcpy(buf, s_promisc_ring.data[slot], (size_t)len);
    __asm__ volatile ("" ::: "memory");   /* compiler barrier before advancing tail */
    s_promisc_ring.tail = (s_promisc_ring.tail + 1) % PROMISC_SLOTS;
    return len;
}

/* ── ARP injection ─────────────────────────────────── */

/*
 * Inject a raw ARP frame using etharp_raw().
 * smac=NULL → use our actual WiFi STA MAC for both Ethernet src and ARP SHA.
 * All IPs are in host byte order; lwIP ip4_addr_t stores network byte order.
 */
static int wrap_arp_send(uint8_t op, const uint8_t *smac, uint32_t sip,
                          const uint8_t *dmac, uint32_t dip)
{
    esp_netif_t *netif_h = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!netif_h) return -1;

    struct netif *lwip_netif = (struct netif *)esp_netif_get_netif_impl(netif_h);
    if (!lwip_netif) return -1;

    /* Resolve sender MAC */
    struct eth_addr eth_src, eth_dst;
    if (smac) {
        memcpy(eth_src.addr, smac, 6);
    } else {
        if (esp_wifi_get_mac(WIFI_IF_STA, eth_src.addr) != ESP_OK) return -1;
    }
    if (!dmac) return -1;
    memcpy(eth_dst.addr, dmac, 6);

    /*
     * etharp_raw() is static in lwIP - build the ARP frame ourselves.
     * PBUF_LINK reserves headroom so ethernet_output() can prepend the
     * Ethernet header via pbuf_add_header() without reallocation.
     */
    struct pbuf *p = pbuf_alloc(PBUF_LINK, SIZEOF_ETHARP_HDR, PBUF_RAM);
    if (!p) return -1;

    struct etharp_hdr *hdr = (struct etharp_hdr *)p->payload;
    hdr->hwtype   = PP_HTONS(1);           /* HWTYPE_ETHERNET = 1         */
    hdr->proto    = PP_HTONS(ETHTYPE_IP);  /* 0x0800                      */
    hdr->hwlen    = 6;
    hdr->protolen = 4;
    hdr->opcode   = lwip_htons((u16_t)op);
    memcpy(&hdr->shwaddr, eth_src.addr, 6);   /* ARP sender MAC            */
    uint32_t sip_n = lwip_htonl(sip);
    memcpy(&hdr->sipaddr, &sip_n, 4);          /* ARP sender IP             */
    memcpy(&hdr->dhwaddr, dmac, 6);            /* ARP target MAC            */
    uint32_t dip_n = lwip_htonl(dip);
    memcpy(&hdr->dipaddr, &dip_n, 4);          /* ARP target IP             */

    err_t rc;
    LOCK_TCPIP_CORE();
    rc = ethernet_output(lwip_netif, p, &eth_src, &eth_dst, ETHTYPE_ARP);
    UNLOCK_TCPIP_CORE();

    pbuf_free(p);
    return (rc == ERR_OK) ? 0 : -1;
}

/* ── Sync primitives ───────────────────────────────── */

static void *wrap_mutex_create(void)
{
    void *m = (void *)xSemaphoreCreateMutex();
    if (m) (void)espm_own_add(ESPM_OWN_MUTEX, (intptr_t)m);
    return m;
}

static int wrap_mutex_take(void *handle, uint32_t timeout_ms)
{
    if (!handle) return 0;
    return (xSemaphoreTake((SemaphoreHandle_t)handle,
                            espm_ms_to_ticks(timeout_ms)) == pdTRUE) ? 1 : 0;
}

/* Only the task that holds a mutex may give it back. FreeRTOS asserts on a give from another task while someone holds it (priority
 * disinheritance), and an assert in kernel code reboots the device: the module cannot be told apart from the firmware there. The holder is
 * checked first; a give from any other task is refused and does nothing. */
/* MUTEXGIVE-CORE-BEGIN */
static void wrap_mutex_give(void *handle)
{
    if (!handle) return;
    SemaphoreHandle_t m = (SemaphoreHandle_t)handle;
    if (xSemaphoreGetMutexHolder(m) != xTaskGetCurrentTaskHandle()) return;
    xSemaphoreGive(m);
}
/* MUTEXGIVE-CORE-END */

static void wrap_mutex_delete(void *handle)
{
    if (!handle) return;
    espm_own_drop(ESPM_OWN_MUTEX, (intptr_t)handle);
    vSemaphoreDelete((SemaphoreHandle_t)handle);
}

static void *wrap_queue_create(uint32_t len, uint32_t item_size)
{
    void *q = (void *)xQueueCreate((UBaseType_t)len, (UBaseType_t)item_size);
    if (q) (void)espm_own_add(ESPM_OWN_QUEUE, (intptr_t)q);
    return q;
}

static int wrap_queue_send(void *handle, const void *item, uint32_t timeout_ms)
{
    if (!handle || !item) return -1;
    return (xQueueSend((QueueHandle_t)handle, item,
                        espm_ms_to_ticks(timeout_ms)) == pdPASS) ? 0 : -1;
}

static int wrap_queue_recv(void *handle, void *item, uint32_t timeout_ms)
{
    if (!handle || !item) return -1;
    return (xQueueReceive((QueueHandle_t)handle, item,
                           espm_ms_to_ticks(timeout_ms)) == pdPASS) ? 0 : -1;
}

static void wrap_queue_delete(void *handle)
{
    if (!handle) return;
    espm_own_drop(ESPM_OWN_QUEUE, (intptr_t)handle);
    vQueueDelete((QueueHandle_t)handle);
}

/* ── Random ────────────────────────────────────────── */

static void wrap_random_bytes(void *buf, size_t len)
{
    if (!buf || len == 0) return;
    uint8_t *p = (uint8_t *)buf;
    while (len >= 4) {
        uint32_t r = esp_random();
        memcpy(p, &r, 4);
        p   += 4;
        len -= 4;
    }
    if (len > 0) {
        uint32_t r = esp_random();
        memcpy(p, &r, len);
    }
}

/* ── Module-private NVS storage ───────────────────── */

/*
 * The NVS namespace of a module is the name the registry holds for it: the name of
 * the module that owns the calling task, resolved as task_create resolves it (the
 * module's own task, a task of the firmware running one of its handlers, a task made
 * by task_create at any depth). The name of the calling task plays no part: every
 * command handler runs on the one task the firmware owns, and a task made by
 * task_create carries a name the module chose. A caller that belongs to no module
 * gets -1 and nothing is opened.
 */
/* A registration name holds 15 characters and a terminator, which is what NVS accepts as a namespace. */
_Static_assert(ESPM_NAME_MAX <= 16, "a registration name no longer fits an NVS namespace (15 characters)");

static int module_nvs_namespace(char ns[ESPM_NAME_MAX])
{
    if (!espm_registry_current_owner(ns)) {
        ESP_LOGW(TAG, "nvs_*: refused, the calling task belongs to no loaded module");
        return -1;
    }
    return 0;
}

static int wrap_nvs_set(const char *key, const void *data, size_t len)
{
    if (!key || !data || len == 0) return -1;
    char ns[ESPM_NAME_MAX];
    if (module_nvs_namespace(ns) != 0) return -1;
    /* The NVS lock is global and held while the flash is written: a task deleted inside these calls leaves it taken for the whole firmware.
     * The three NVS syscalls are regions (espm_registry_priv.h): nothing deletes the task until the call returns. Refused when the module is
     * being taken down. */
    if (!espm_registry_region_enter()) return -1;

    int rc = -1;
    nvs_handle_t h;
    if (nvs_open(ns, NVS_READWRITE, &h) == ESP_OK) {
        esp_err_t err = nvs_set_blob(h, key, data, len);
        if (err == ESP_OK) nvs_commit(h);
        nvs_close(h);
        rc = (err == ESP_OK) ? 0 : -1;
    }
    espm_registry_region_leave();
    return rc;
}

static int wrap_nvs_get(const char *key, void *buf, size_t *len)
{
    if (!key || !buf || !len) return -1;
    char ns[ESPM_NAME_MAX];
    if (module_nvs_namespace(ns) != 0) return -1;
    if (!espm_registry_region_enter()) return -1;      /* a region, see wrap_nvs_set */

    int rc = -1;
    nvs_handle_t h;
    if (nvs_open(ns, NVS_READONLY, &h) == ESP_OK) {
        esp_err_t err = nvs_get_blob(h, key, buf, len);
        nvs_close(h);
        rc = (err == ESP_OK) ? 0 : -1;
    }
    espm_registry_region_leave();
    return rc;
}

static int wrap_nvs_del(const char *key)
{
    if (!key) return -1;
    char ns[ESPM_NAME_MAX];
    if (module_nvs_namespace(ns) != 0) return -1;
    if (!espm_registry_region_enter()) return -1;      /* a region, see wrap_nvs_set */

    int rc = -1;
    nvs_handle_t h;
    if (nvs_open(ns, NVS_READWRITE, &h) == ESP_OK) {
        esp_err_t err = nvs_erase_key(h, key);
        if (err == ESP_OK) nvs_commit(h);
        nvs_close(h);
        rc = (err == ESP_OK) ? 0 : -1;
    }
    espm_registry_region_leave();
    return rc;
}

/* ── Crypto ────────────────────────────────────────── */

static int wrap_hmac_sha256(const void *key, size_t klen,
                             const void *data, size_t dlen, void *out)
{
    if (!key || !data || !out) return -1;
    const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (!md) return -1;
    return (mbedtls_md_hmac(md,
                             (const uint8_t *)key,  klen,
                             (const uint8_t *)data, dlen,
                             (uint8_t *)out) == 0) ? 0 : -1;
}

static int wrap_chacha20(const uint8_t key[32], const uint8_t nonce[12],
                          uint32_t counter, const void *in, size_t len, void *out)
{
    if (!key || !nonce || !in || !out) return -1;
    return (mbedtls_chacha20_crypt(key, nonce, counter, len,
                                    (const uint8_t *)in,
                                    (uint8_t *)out) == 0) ? 0 : -1;
}

/* ── UART ──────────────────────────────────────────── */

/* Defined in the SPI section below: forward-declared so
 * espm_bus_driver_delete, which precedes it in this file for historical
 * reasons (UART landed first), can call it. */
static int spi_bus_teardown(int host);
/* UART / I2C teardowns (role-aware state reset), defined in their blocks below. */
static int uart_bus_teardown(int port);
static int i2c_bus_teardown(int port);
/* Same for the ADC unit teardown, defined in the ADC block below. */
static int adc_bus_teardown(int idx);
/* TWAI / RMT / 1-Wire teardowns, defined in the blocks below. */
static int twai_bus_teardown(int c);
static int rmt_tx_bus_teardown(int slot);
static int rmt_rx_bus_teardown(int slot);
static int onewire_bus_teardown(int line);
/* DAC / PWM / PCNT teardowns, defined in the blocks below. */
static int dac_bus_teardown(int ch);
static int pwm_bus_teardown(int ch);
static int pcnt_bus_teardown(int unit);

/* Driver removal for a bus being handed on (registry: DIRTY -> claim). Runs
 * ONLY on a claiming module's task (bounded by its watchdog): never from the
 * dispatcher, on_module_killed or _finish_teardown. Blocking. Not
 * bounded by a timeout of our own: uart_driver_delete / i2c_driver_delete /
 * spi_bus_remove_device+spi_bus_free take the driver's own locks (a task
 * force-deleted mid-transfer could hold one). Not measured: that hang was not
 * reproduced for any of the three bus types. The TWAI / RMT / 1-Wire teardowns take their
 * resource lock with a bounded delay.
 * a bus type without a case is an ERROR, not "uninstalled": the old
 * `default: return 0` would have reported a still-installed driver as gone. */
/* DRVDEL-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
int espm_bus_driver_delete(int type, int index)
{
    switch (type) {
    case ESPM_BUS_UART:
        return uart_bus_teardown(index);   /* also resets the role / event state */
    case ESPM_BUS_I2C:
        return i2c_bus_teardown(index);    /* the one driver delete serves both roles */
    case ESPM_BUS_SPI:
        return spi_bus_teardown(index);
    case ESPM_BUS_ADC:
        return adc_bus_teardown(index);
    case ESPM_BUS_TWAI:
        return twai_bus_teardown(index);
    case ESPM_BUS_RMT_TX:
        return rmt_tx_bus_teardown(index);
    case ESPM_BUS_RMT_RX:
        return rmt_rx_bus_teardown(index);
    case ESPM_BUS_ONEWIRE:
        return onewire_bus_teardown(index);
    case ESPM_BUS_DAC:
        return dac_bus_teardown(index);
    case ESPM_BUS_PWM:
        return pwm_bus_teardown(index);
    case ESPM_BUS_PCNT:
        return pcnt_bus_teardown(index);
    default:
        return -EINVAL;
    }
}
/* DRVDEL-CORE-END */

/* ── UART: simple port + framing role ────────────────────────
 * One port is
 * ONE bus-table entry (ESPM_BUS_UART, port); the role is an attribute kept here
 * under s_uart_lock[port]: ESPM_ROLE_MASTER = plain uart_init, ESPM_ROLE_SLAVE =
 * uart_init_ex (an event queue installed). A *_init in the OTHER role is -EBUSY
 * BEFORE any reconfiguration (uart_param_config would silently rewrite the
 * live frame format). Events are sticky COALESCED bits, drained by uart_read AND
 * uart_poll_event (the IDF queue also carries one UART_DATA per received chunk;
 * left alone it would fill and the faults would be lost without a signal).
 * uart_driver_delete lives ONLY in uart_bus_teardown, reached from
 * espm_bus_driver_delete at the claim of a DIRTY port, on the claimer's task.
 * Module pointers are never touched while s_uart_lock is held, and nothing
 * blocking is waited for under it (the lock only guards role/state snapshots).
 * No wrapper returns a literal -1: it is -EPERM, the code of possession. */
/* UARTX-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#ifndef ESPM_UART_LOCK_MS
#define ESPM_UART_LOCK_MS           2000u   /* bounded: never portMAX_DELAY */
#endif
#ifndef ESPM_UART_TEARDOWN_LOCK_MS
#define ESPM_UART_TEARDOWN_LOCK_MS  5000u
#endif
#define ESPM_UART_EVT_QUEUE         32      /* driver event queue depth */

typedef struct {
    bool          up;
    uint8_t       role;                 /* ESPM_ROLE_* */
    uint32_t      baud;                 /* both roles: send_break estimates its duration from it */
    int           tx_pin, rx_pin;
    uint8_t       data_bits, parity, stop_bits;   /* ROLE_SLAVE only (idempotence) */
    QueueHandle_t q;                    /* ROLE_SLAVE only: created by the driver install */
} uart_port_state_t;

static uart_port_state_t s_uart[ESPM_BUS_INDEX_MAX];
static uint8_t           s_uart_pending[ESPM_BUS_INDEX_MAX];   /* sticky fault bits, 1 << ESPM_UART_EVT_* */
/* Locks live OUTSIDE the state (a memset of the state must never wipe a handle). */
static StaticSemaphore_t s_uart_lock_buf[ESPM_BUS_INDEX_MAX];
static SemaphoreHandle_t s_uart_lock[ESPM_BUS_INDEX_MAX];

static void uart_locks_init(void)
{
    for (int i = 0; i < ESPM_BUS_INDEX_MAX; i++)
        if (!s_uart_lock[i])
            s_uart_lock[i] = xSemaphoreCreateMutexStatic(&s_uart_lock_buf[i]);
}

/* Driver removal for a port handed on (DIRTY -> claim), claiming task only.
 * Idempotent. A failure -> -EIO and the registry QUARANTINES the port. */
static int uart_bus_teardown(int port)
{
    if (port < 0 || port >= ESPM_BUS_INDEX_MAX) return 0;
    if (xSemaphoreTake(s_uart_lock[port], pdMS_TO_TICKS(ESPM_UART_TEARDOWN_LOCK_MS)) != pdTRUE)
        return -EBUSY;
    int rc = 0;
    if (uart_is_driver_installed((uart_port_t)port) &&
        uart_driver_delete((uart_port_t)port) != ESP_OK)
        rc = -EIO;
    if (rc == 0) {   /* role back to MASTER, queue handle gone, faults forgotten */
        memset(&s_uart[port], 0, sizeof(s_uart[port]));
        __atomic_store_n(&s_uart_pending[port], 0, __ATOMIC_RELAXED);
    }
    xSemaphoreGive(s_uart_lock[port]);
    return rc;
}

/* reinit: this module already held the port (a repeated init to change the
 * baud rate), so a driver already installed is its own and is fine. On a
 * fresh claim INVALID_STATE means a driver nobody here installed (typically
 * the console), which used to be taken as success and is now an error. */
static int uart_bring_up(int port, uint32_t baud, int tx_pin, int rx_pin, bool reinit)
{
    if (xSemaphoreTake(s_uart_lock[port], pdMS_TO_TICKS(ESPM_UART_LOCK_MS)) != pdTRUE)
        return -EBUSY;
    if (s_uart[port].up && s_uart[port].role != ESPM_ROLE_MASTER) {   /* role clash, before any reconfiguration */
        xSemaphoreGive(s_uart_lock[port]);
        return -EBUSY;
    }
    uart_config_t cfg = {
        .baud_rate  = (int)baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    int rc = 0;
    /* Never a literal -1: that is -EPERM, the code of POSSESSION (espm_hw_io_check). */
    esp_err_t e = uart_param_config((uart_port_t)port, &cfg);
    if (e == ESP_OK)
        e = uart_set_pin((uart_port_t)port, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (e != ESP_OK) {
        rc = espm_errno_from_idf(e);
    } else {
        /* Install with 256-byte RX buffer; no TX buffer (blocking writes) */
        e = uart_driver_install((uart_port_t)port, 256, 0, 0, NULL, 0);
        if (e != ESP_OK) rc = (e == ESP_ERR_INVALID_STATE && reinit) ? 0 : espm_install_errno(e);
    }
    if (rc == 0) {
        s_uart[port].up = true; s_uart[port].role = ESPM_ROLE_MASTER;
        s_uart[port].baud = baud; s_uart[port].tx_pin = tx_pin; s_uart[port].rx_pin = rx_pin;
    }
    xSemaphoreGive(s_uart_lock[port]);
    return rc;
}

static int wrap_uart_init(int port, uint32_t baud, int tx_pin, int rx_pin)
{
    /* Forbidden pin -> -EPERM, bus held by another module -> -EBUSY. Must stay
     * ahead of any peripheral configuration (test_host checks the order).
     * fresh = THIS call took the claim (no snapshot taken before the gate). */
    bool fresh = false;
    int gate = espm_hw_gate_uart_x(port, tx_pin, rx_pin, &fresh);
    if (gate != 0) return gate;
    /* A failed bring-up must not keep the claim (see espm_hw_init_result). */
    return espm_hw_init_result(ESPM_BUS_UART, port, fresh,
                               uart_bring_up(port, baud, tx_pin, rx_pin, !fresh));
}

/* uart_init_ex: 8 data bits max, parity none/even/odd, 1 or 2 stop bits, WITH
 * an event queue. One configuration per module life; repeated with the same
 * parameters -> 0 (nothing reinstalled), different ones -> -EBUSY (reinstalling
 * under a task blocked in uart_poll_event would free its queue under it). */
static int uart_ex_bring_up(int port, uint32_t baud, int tx_pin, int rx_pin,
                            uint8_t data_bits, uint8_t parity, uint8_t stop_bits)
{
    if (xSemaphoreTake(s_uart_lock[port], pdMS_TO_TICKS(ESPM_UART_LOCK_MS)) != pdTRUE)
        return -EBUSY;
    int rc = 0;
    uart_port_state_t *s = &s_uart[port];
    if (s->up) {   /* role differs, or parameters differ: both BEFORE any reconfiguration */
        rc = (s->role == ESPM_ROLE_SLAVE && s->baud == baud && s->tx_pin == tx_pin &&
              s->rx_pin == rx_pin && s->data_bits == data_bits && s->parity == parity &&
              s->stop_bits == stop_bits) ? 0 : -EBUSY;
        xSemaphoreGive(s_uart_lock[port]);
        return rc;
    }
    uart_config_t cfg = {
        .baud_rate  = (int)baud,
        .data_bits  = (uart_word_length_t)(UART_DATA_5_BITS + (data_bits - 5)),
        .parity     = parity == 0 ? UART_PARITY_DISABLE : parity == 1 ? UART_PARITY_EVEN : UART_PARITY_ODD,
        .stop_bits  = stop_bits == 2 ? UART_STOP_BITS_2 : UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t e = uart_param_config((uart_port_t)port, &cfg);
    if (e == ESP_OK)
        e = uart_set_pin((uart_port_t)port, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    QueueHandle_t q = NULL;
    if (e == ESP_OK)
        e = uart_driver_install((uart_port_t)port, 256, 0, ESPM_UART_EVT_QUEUE, &q, 0);
    if (e != ESP_OK) {
        /* INVALID_STATE: a driver nobody here installed (console, firmware): not ours */
        rc = (e == ESP_ERR_INVALID_STATE) ? -EBUSY
           : (e == ESP_ERR_NO_MEM)        ? -ENOMEM
           : (e == ESP_ERR_INVALID_ARG)   ? -EINVAL : -EIO;
    } else {
        s->up = true; s->role = ESPM_ROLE_SLAVE; s->baud = baud;
        s->tx_pin = tx_pin; s->rx_pin = rx_pin;
        s->data_bits = data_bits; s->parity = parity; s->stop_bits = stop_bits;
        s->q = q;
        __atomic_store_n(&s_uart_pending[port], 0, __ATOMIC_RELAXED);
    }
    xSemaphoreGive(s_uart_lock[port]);
    return rc;
}

static int wrap_uart_init_ex(int port, uint32_t baud, int tx_pin, int rx_pin,
                             uint8_t data_bits, uint8_t parity, uint8_t stop_bits)
{
    bool fresh = false;
    int gate = espm_hw_gate_uart_ex_x(port, baud, tx_pin, rx_pin, data_bits, parity, stop_bits, &fresh);
    if (gate != 0) return gate;
    return espm_hw_init_result(ESPM_BUS_UART, port, fresh,
                               uart_ex_bring_up(port, baud, tx_pin, rx_pin, data_bits, parity, stop_bits));
}

/* Latch one driver event into the sticky mask (UART_DATA and the rest are
 * dropped: the queue is only here to carry faults). No lock: one atomic OR. */
static void uart_event_latch(int port, int driver_event)
{
    int evt;
    switch (driver_event) {
    case UART_BREAK:       evt = ESPM_UART_EVT_BREAK;      break;
    case UART_PARITY_ERR:  evt = ESPM_UART_EVT_PARITY_ERR; break;
    case UART_FRAME_ERR:   evt = ESPM_UART_EVT_FRAME_ERR;  break;
    case UART_FIFO_OVF:
    case UART_BUFFER_FULL: evt = ESPM_UART_EVT_OVERFLOW;   break;
    default: return;
    }
    __atomic_fetch_or(&s_uart_pending[port], (uint8_t)(1u << evt), __ATOMIC_RELAXED);
}

/* Non-blocking: empty the queue into the sticky mask. */
static void uart_events_drain(int port, QueueHandle_t q)
{
    uart_event_t ev;
    while (q && xQueueReceive(q, &ev, 0) == pdTRUE) uart_event_latch(port, (int)ev.type);
}

/* Lowest pending fault, consumed (atomic); ESPM_UART_EVT_NONE when none. */
static uint8_t uart_pending_take(int port)
{
    for (int e = ESPM_UART_EVT_BREAK; e <= ESPM_UART_EVT_OVERFLOW; e++) {
        uint8_t bit = (uint8_t)(1u << e);
        if (__atomic_fetch_and(&s_uart_pending[port], (uint8_t)~bit, __ATOMIC_RELAXED) & bit)
            return (uint8_t)e;
    }
    return ESPM_UART_EVT_NONE;
}

static int wrap_uart_read(int port, void *buf, size_t len, uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_UART, port);
    if (chk != 0) return chk;
    /* ROLE_SLAVE: drain the event queue first, so a module that only ever reads
     * cannot let UART_DATA events fill it and lose the faults behind them. */
    if (port >= 0 && port < ESPM_BUS_INDEX_MAX && s_uart[port].role == ESPM_ROLE_SLAVE) {
        if (xSemaphoreTake(s_uart_lock[port], pdMS_TO_TICKS(ESPM_UART_LOCK_MS)) != pdTRUE)
            return -EAGAIN;
        chk = espm_hw_io_check(ESPM_BUS_UART, port);   /* possession again, lock is ours */
        if (chk == 0 && s_uart[port].up && s_uart[port].role == ESPM_ROLE_SLAVE)
            uart_events_drain(port, s_uart[port].q);
        xSemaphoreGive(s_uart_lock[port]);
        if (chk != 0) return chk;
    }
    if (timeout_ms > ESPM_HW_TIMEOUT_MAX_MS) return -EINVAL;   /* rejected, never clamped silently: a long wait sits inside the driver's lock */
    int n = uart_read_bytes((uart_port_t)port, (uint8_t *)buf,
                             (uint32_t)len, pdMS_TO_TICKS(timeout_ms));
    return (n >= 0) ? n : -EINVAL;   /* uart_read_bytes: -1 = parameter error */
}

/* All of data goes out, then TX is held low break_bits bit times. The IDF call
 * blocks (portMAX_DELAY on its TX lock) for as long as the baud rate needs, so
 * the duration is ESTIMATED (12 bits per byte: start + 8 + parity + 2 stop, the
 * worst case) and a call over the 5 s bound is refused (-ERANGE), nothing sent. */
static int wrap_uart_send_break(int port, const void *data, size_t len, int break_bits)
{
    int chk = espm_hw_io_check(ESPM_BUS_UART, port);
    if (chk != 0) return chk;
    if (port < 0 || port >= ESPM_BUS_INDEX_MAX) return -EPERM;
    if (!data || len == 0 || len > ESPM_UART_BREAK_DATA_MAX) return -EINVAL;
    if (break_bits < 1 || break_bits > 255) return -EINVAL;
    uint8_t tmp[ESPM_UART_BREAK_DATA_MAX];
    memcpy(tmp, data, len);                         /* module pointer: before the lock, never under it */
    if (xSemaphoreTake(s_uart_lock[port], pdMS_TO_TICKS(ESPM_UART_LOCK_MS)) != pdTRUE)
        return -EAGAIN;
    uint32_t baud = 0;
    chk = espm_hw_io_check(ESPM_BUS_UART, port);   /* possession again, lock is ours */
    if (chk == 0) { if (s_uart[port].up) baud = s_uart[port].baud; else chk = -EPERM; }
    xSemaphoreGive(s_uart_lock[port]);
    if (chk != 0) return chk;
    if (baud == 0) return -EIO;                     /* never divide by an unrecorded baud */
    uint64_t bits = (uint64_t)len * 12u + (uint64_t)break_bits;
    uint64_t ms = (bits * 1000u + baud - 1u) / baud;
    if (ms > ESPM_HW_TIMEOUT_MAX_MS) return -ERANGE;
    int n = uart_write_bytes_with_break((uart_port_t)port, tmp, len, break_bits);
    return (n == (int)len) ? (int)len : -EIO;
}

/* Waits for ONE fault event. 0 and *evt_type = ESPM_UART_EVT_*; -ETIMEDOUT and
 * *evt_type = 0 when no FAULT came in timeout_ms (received data is not an
 * event). Each loop turn takes the lock only to re-check possession and drain;
 * the blocking wait on the queue is OUTSIDE it. */
static int wrap_uart_poll_event(int port, uint8_t *evt_type, uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_UART, port);
    if (chk != 0) return chk;
    if (port < 0 || port >= ESPM_BUS_INDEX_MAX) return -EPERM;
    if (!evt_type || timeout_ms > ESPM_HW_TIMEOUT_MAX_MS) return -EINVAL;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    uint8_t got = ESPM_UART_EVT_NONE;
    int rc;
    for (;;) {
        if (xSemaphoreTake(s_uart_lock[port], pdMS_TO_TICKS(ESPM_UART_LOCK_MS)) != pdTRUE) {
            rc = -EAGAIN; break;
        }
        QueueHandle_t q = NULL;
        chk = espm_hw_io_check(ESPM_BUS_UART, port);   /* possession again, lock is ours */
        if (chk != 0) rc = chk;
        else if (!s_uart[port].up) rc = -EPERM;
        else if (s_uart[port].role != ESPM_ROLE_SLAVE) rc = -ENOTSUP;   /* plain uart_init: no queue */
        else {
            q = s_uart[port].q;
            if (!q) {
                rc = -EIO;
            } else {
                rc = 0;
                uart_events_drain(port, q);
                got = uart_pending_take(port);
            }
        }
        xSemaphoreGive(s_uart_lock[port]);
        if (rc != 0 || got != ESPM_UART_EVT_NONE) break;
        int64_t left = deadline - esp_timer_get_time();
        if (left <= 0) { rc = -ETIMEDOUT; break; }
        uart_event_t ev;
        if (xQueueReceive(q, &ev, pdMS_TO_TICKS((left + 999) / 1000)) != pdTRUE) { rc = -ETIMEDOUT; break; }
        uart_event_latch(port, (int)ev.type);
    }
    if (rc == 0) *evt_type = got;                    /* module pointer: no lock held */
    else if (rc == -ETIMEDOUT) *evt_type = ESPM_UART_EVT_NONE;
    return rc;
}
/* UARTX-CORE-END */

static int wrap_uart_write(int port, const void *data, size_t len)
{
    int chk = espm_hw_io_check(ESPM_BUS_UART, port);
    if (chk != 0) return chk;
    int n = uart_write_bytes((uart_port_t)port, (const char *)data, len);
    return (n >= 0) ? n : -EINVAL;   /* uart_write_bytes: -1 = parameter error */
}

/* bounded write. The driver is installed with no TX buffer, so
 * uart_write_bytes blocks with no timeout until the FIFO took every byte (a
 * receiver that never drains, no HW flow control: forever). uart_tx_chars
 * never blocks: it returns what fit. Loop on it against a deadline. Returns
 * the bytes queued (may be < len when the delay expires), or -errno. */
static int wrap_uart_write_timeout(int port, const void *data, size_t len,
                                   uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_UART, port);
    if (chk != 0) return chk;
    if (len == 0) return 0;
    if (!data) return -EINVAL;
    const char *p = (const char *)data;
    size_t sent = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (sent < len) {
        int n = uart_tx_chars((uart_port_t)port, p + sent, len - sent);
        if (n < 0) return sent ? (int)sent : -EINVAL;
        sent += (size_t)n;
        if (sent >= len || esp_timer_get_time() >= deadline) break;
        vTaskDelay(1);
    }
    return (int)sent;
}

/* ── I2C: master + slave role ────────────────────────────────
 * Same shape as
 * UART: one bus-table entry (ESPM_BUS_I2C, port), the role kept here under
 * s_i2c_lock[port]. A master *_init on a slave port (and the reverse) is -EBUSY
 * BEFORE i2c_param_config (it would overwrite the live slave config). A
 * master transfer on a slave port, or a slave call on a master port, is
 * -ENOTSUP. i2c_driver_delete lives ONLY in i2c_bus_teardown.
 *
 * !! I2C SLAVE LIMITS (decision D-I2C-1, the operator keeps or drops it at merge) !!
 * The slave rides on the LEGACY driver (the only one that coexists with the
 * master: linking the new i2c_slave.h driver with it abort()s the firmware AT
 * BOOT, i2c.c check_i2c_driver_conflict). That driver gives NO completeness
 * guarantee, and this code does not pretend otherwise:
 *   - RX: when the 256-byte ring is full the NEWEST bytes are lost, silently
 *     (the ISR ignores xRingbufferSendFromISR's result): no counter, no error,
 *     and -EOVERFLOW is therefore NEVER returned by i2c_slave_*.
 *   - TX: i2c_slave_write_buffer APPENDS; there is no public flush, so a queued
 *     response cannot be replaced or withdrawn, and what a master reads beyond
 *     the queued bytes is NOT specified (not measured).
 *   - poll_write has no transaction boundary and collects for the whole delay.
 * Silicon with an external master is not measured (nothing here is validated on a board).
 * No wrapper returns a literal -1: it is -EPERM, the code of possession. */
/* I2CS-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#ifndef ESPM_I2C_LOCK_MS
#define ESPM_I2C_LOCK_MS            2000u   /* bounded: never portMAX_DELAY */
#endif
#ifndef ESPM_I2C_TEARDOWN_LOCK_MS
#define ESPM_I2C_TEARDOWN_LOCK_MS   5000u
#endif

typedef struct {
    bool     up;
    uint8_t  role;                  /* ESPM_ROLE_* */
    int      sda_pin, scl_pin;
    uint8_t  addr7;                 /* ROLE_SLAVE only (idempotence) */
} i2c_port_state_t;

static i2c_port_state_t  s_i2c[ESPM_BUS_INDEX_MAX];
/* Locks live OUTSIDE the state (a memset of the state must never wipe a handle). */
static StaticSemaphore_t s_i2c_lock_buf[ESPM_BUS_INDEX_MAX];
static SemaphoreHandle_t s_i2c_lock[ESPM_BUS_INDEX_MAX];

static void i2c_locks_init(void)
{
    for (int i = 0; i < ESPM_BUS_INDEX_MAX; i++)
        if (!s_i2c_lock[i])
            s_i2c_lock[i] = xSemaphoreCreateMutexStatic(&s_i2c_lock_buf[i]);
}

/* Driver removal for a port handed on (DIRTY -> claim), claiming task only.
 * i2c_driver_delete rejects a port that is not installed: same as done. */
static int i2c_bus_teardown(int port)
{
    if (port < 0 || port >= ESPM_BUS_INDEX_MAX) return 0;
    if (xSemaphoreTake(s_i2c_lock[port], pdMS_TO_TICKS(ESPM_I2C_TEARDOWN_LOCK_MS)) != pdTRUE)
        return -EBUSY;
    esp_err_t e = i2c_driver_delete((i2c_port_t)port);
    int rc = (e == ESP_OK || e == ESP_ERR_INVALID_STATE) ? 0 : -EIO;
    if (rc == 0) memset(&s_i2c[port], 0, sizeof(s_i2c[port]));
    xSemaphoreGive(s_i2c_lock[port]);
    return rc;
}

static int i2c_bring_up(int port, int sda_pin, int scl_pin, uint32_t freq_hz, bool reinit)
{
    if (xSemaphoreTake(s_i2c_lock[port], pdMS_TO_TICKS(ESPM_I2C_LOCK_MS)) != pdTRUE)
        return -EBUSY;
    if (s_i2c[port].up && s_i2c[port].role != ESPM_ROLE_MASTER) {   /* role clash, before any reconfiguration */
        xSemaphoreGive(s_i2c_lock[port]);
        return -EBUSY;
    }
    i2c_config_t cfg = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = sda_pin,
        .scl_io_num       = scl_pin,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = freq_hz,
    };
    int rc = 0;
    esp_err_t pe = i2c_param_config((i2c_port_t)port, &cfg);
    if (pe != ESP_OK) {
        rc = espm_errno_from_idf(pe);   /* never -1: that is -EPERM, the code of possession */
    } else {
        esp_err_t err = i2c_driver_install((i2c_port_t)port, I2C_MODE_MASTER, 0, 0, 0);
        if (err != ESP_OK) rc = (err == ESP_ERR_INVALID_STATE && reinit) ? 0 : espm_install_errno(err);
    }
    if (rc == 0) {
        s_i2c[port].up = true; s_i2c[port].role = ESPM_ROLE_MASTER;
        s_i2c[port].sda_pin = sda_pin; s_i2c[port].scl_pin = scl_pin;
    }
    xSemaphoreGive(s_i2c_lock[port]);
    return rc;
}

static int wrap_i2c_init(int port, int sda_pin, int scl_pin, uint32_t freq_hz)
{
    /* Same contract as wrap_uart_init: gate first, configure second, and a
     * failed configure gives back the claim this call took. */
    bool fresh = false;
    int gate = espm_hw_gate_i2c_x(port, sda_pin, scl_pin, &fresh);
    if (gate != 0) return gate;
    return espm_hw_init_result(ESPM_BUS_I2C, port, fresh,
                               i2c_bring_up(port, sda_pin, scl_pin, freq_hz, !fresh));
}

/* a master transfer on a port open as a SLAVE is a valid call this mode
 * does not support. Called right after the possession check. */
static int i2c_master_role_check(int port)
{
    if (port >= 0 && port < ESPM_BUS_INDEX_MAX && s_i2c[port].up &&
        s_i2c[port].role == ESPM_ROLE_SLAVE) return -ENOTSUP;
    return 0;
}

static int wrap_i2c_write(int port, uint8_t addr,
                           const void *data, size_t len)
{
    int chk = espm_hw_io_check(ESPM_BUS_I2C, port);
    if (chk != 0) return chk;
    chk = i2c_master_role_check(port);
    if (chk != 0) return chk;
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (uint8_t)((addr << 1) | I2C_MASTER_WRITE), true);
    if (len > 0)
        i2c_master_write(cmd, (uint8_t *)data, len, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin((i2c_port_t)port, cmd,
                                          pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return (ret == ESP_OK) ? 0 : espm_i2c_errno_from_idf(ret);   /* never -1 (== -EPERM, possession) */
}

static int wrap_i2c_read(int port, uint8_t addr, void *buf, size_t len)
{
    int chk = espm_hw_io_check(ESPM_BUS_I2C, port);
    if (chk != 0) return chk;
    chk = i2c_master_role_check(port);
    if (chk != 0) return chk;
    if (len == 0) return 0;
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (uint8_t)((addr << 1) | I2C_MASTER_READ), true);
    if (len > 1)
        i2c_master_read(cmd, (uint8_t *)buf, len - 1, I2C_MASTER_ACK);
    i2c_master_read_byte(cmd, (uint8_t *)buf + len - 1, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin((i2c_port_t)port, cmd,
                                          pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return (ret == ESP_OK) ? (int)len : espm_i2c_errno_from_idf(ret);   /* never -1 (== -EPERM, possession) */
}

/* write then read in ONE transaction, repeated START between them (no
 * STOP), bounded by timeout_ms. wlen==0: read only; rlen==0: write only.
 * Returns wlen+rlen on success, -ETIMEDOUT, -EINVAL, -ENODEV (no ACK),
 * -EIO (bus/arbitration error). Never -EPERM: that is possession only. */
static int wrap_i2c_xfer(int port, uint8_t addr, const void *wbuf, size_t wlen,
                         void *rbuf, size_t rlen, uint32_t timeout_ms)
{
    int chk = espm_hw_i2c_check_xfer(port, addr, wbuf, wlen, rbuf, rlen);
    if (chk != 0) return chk;
    chk = i2c_master_role_check(port);
    if (chk != 0) return chk;
    if (timeout_ms > ESPM_HW_TIMEOUT_MAX_MS) return -EINVAL;   /* rejected, never clamped silently */
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (!cmd) return -EAGAIN;
    i2c_master_start(cmd);
    if (wlen > 0) {
        i2c_master_write_byte(cmd, (uint8_t)((addr << 1) | I2C_MASTER_WRITE), true);
        i2c_master_write(cmd, (const uint8_t *)wbuf, wlen, true);
    }
    if (rlen > 0) {
        if (wlen > 0) i2c_master_start(cmd);   /* repeated START */
        i2c_master_write_byte(cmd, (uint8_t)((addr << 1) | I2C_MASTER_READ), true);
        if (rlen > 1)
            i2c_master_read(cmd, (uint8_t *)rbuf, rlen - 1, I2C_MASTER_ACK);
        i2c_master_read_byte(cmd, (uint8_t *)rbuf + rlen - 1, I2C_MASTER_NACK);
    }
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin((i2c_port_t)port, cmd,
                                          pdMS_TO_TICKS(timeout_ms));
    i2c_cmd_link_delete(cmd);
    if (ret == ESP_OK) return (int)(wlen + rlen);
    return espm_i2c_errno_from_idf(ret);
}

/* ── slave ── */

/* one configuration per module life. Identical parameters -> 0 with nothing
 * touched, different ones (or a master already open here) -> -EBUSY. */
static int i2c_slave_bring_up(int port, uint8_t addr7, int sda_pin, int scl_pin)
{
    if (xSemaphoreTake(s_i2c_lock[port], pdMS_TO_TICKS(ESPM_I2C_LOCK_MS)) != pdTRUE)
        return -EBUSY;
    int rc = 0;
    i2c_port_state_t *s = &s_i2c[port];
    if (s->up) {   /* role differs or parameters differ: BEFORE any reconfiguration */
        rc = (s->role == ESPM_ROLE_SLAVE && s->addr7 == addr7 &&
              s->sda_pin == sda_pin && s->scl_pin == scl_pin) ? 0 : -EBUSY;
        xSemaphoreGive(s_i2c_lock[port]);
        return rc;
    }
    i2c_config_t cfg = {
        .mode             = I2C_MODE_SLAVE,
        .sda_io_num       = sda_pin,
        .scl_io_num       = scl_pin,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .slave.addr_10bit_en = 0,
        .slave.slave_addr    = addr7,
        .slave.maximum_speed = 400000,
    };
    esp_err_t e = i2c_param_config((i2c_port_t)port, &cfg);
    if (e == ESP_OK)
        e = i2c_driver_install((i2c_port_t)port, I2C_MODE_SLAVE,
                               ESPM_I2C_SLAVE_BUF, ESPM_I2C_SLAVE_BUF, 0);
    if (e != ESP_OK) {
        /* INVALID_STATE on a port nobody here installed: a driver we do not know is an
         * ERROR, never a success (the master's "reinit" shortcut does not apply) */
        rc = (e == ESP_ERR_INVALID_STATE) ? -EBUSY
           : (e == ESP_ERR_NO_MEM)        ? -ENOMEM
           : (e == ESP_ERR_INVALID_ARG)   ? -EINVAL : -EIO;
    } else {
        s->up = true; s->role = ESPM_ROLE_SLAVE;
        s->addr7 = addr7; s->sda_pin = sda_pin; s->scl_pin = scl_pin;
    }
    xSemaphoreGive(s_i2c_lock[port]);
    return rc;
}

static int wrap_i2c_slave_init(int port, uint8_t addr7, int sda_pin, int scl_pin)
{
    bool fresh = false;
    int gate = espm_hw_gate_i2c_slave_x(port, addr7, sda_pin, scl_pin, &fresh);
    if (gate != 0) return gate;
    return espm_hw_init_result(ESPM_BUS_I2C, port, fresh,
                               i2c_slave_bring_up(port, addr7, sda_pin, scl_pin));
}

/* APPENDS len bytes to the 256-byte TX ring, all or nothing: the ring is a byte
 * buffer whose send is all-or-nothing and the call is made with 0 ticks, so a
 * return different from len means NOTHING was queued (-EAGAIN: no room, retry). */
static int wrap_i2c_slave_set_response(int port, const void *data, size_t len)
{
    int chk = espm_hw_io_check(ESPM_BUS_I2C, port);
    if (chk != 0) return chk;
    if (port < 0 || port >= ESPM_BUS_INDEX_MAX) return -EPERM;
    if (!data || len == 0 || len > ESPM_I2C_SLAVE_BUF) return -EINVAL;
    uint8_t tmp[ESPM_I2C_SLAVE_BUF];
    memcpy(tmp, data, len);                         /* module pointer: before the lock, never under it */
    if (xSemaphoreTake(s_i2c_lock[port], pdMS_TO_TICKS(ESPM_I2C_LOCK_MS)) != pdTRUE)
        return -EAGAIN;
    int rc;
    chk = espm_hw_io_check(ESPM_BUS_I2C, port);   /* possession again, lock is ours */
    if (chk != 0) {
        rc = chk;
    } else if (!s_i2c[port].up) {
        rc = -EPERM;
    } else if (s_i2c[port].role != ESPM_ROLE_SLAVE) {
        rc = -ENOTSUP;
    } else {
        int n = i2c_slave_write_buffer((i2c_port_t)port, tmp, (int)len, 0);
        rc = (n == (int)len) ? (int)len : (n < 0 ? -EIO : -EAGAIN);
    }
    xSemaphoreGive(s_i2c_lock[port]);
    return rc;
}

/* Collects for the WHOLE timeout, up to max bytes (i2c_slave_read_buffer does
 * not return at the first byte). -ETIMEDOUT = no byte at all. The wait is OUTSIDE
 * the lock (a teardown must not starve behind a 5 s wait). */
static int wrap_i2c_slave_poll_write(int port, void *buf, size_t max, uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_I2C, port);
    if (chk != 0) return chk;
    if (port < 0 || port >= ESPM_BUS_INDEX_MAX) return -EPERM;
    if (!buf || max == 0 || max > ESPM_I2C_SLAVE_BUF || timeout_ms > ESPM_HW_TIMEOUT_MAX_MS)
        return -EINVAL;
    if (xSemaphoreTake(s_i2c_lock[port], pdMS_TO_TICKS(ESPM_I2C_LOCK_MS)) != pdTRUE)
        return -EAGAIN;
    int rc = 0;
    chk = espm_hw_io_check(ESPM_BUS_I2C, port);   /* possession again, lock is ours */
    if (chk != 0) rc = chk;
    else if (!s_i2c[port].up) rc = -EPERM;
    else if (s_i2c[port].role != ESPM_ROLE_SLAVE) rc = -ENOTSUP;
    xSemaphoreGive(s_i2c_lock[port]);
    if (rc != 0) return rc;
    uint8_t tmp[ESPM_I2C_SLAVE_BUF];
    int n = i2c_slave_read_buffer((i2c_port_t)port, tmp, max, pdMS_TO_TICKS(timeout_ms));
    if (n < 0) return -EIO;
    if (n == 0) return -ETIMEDOUT;
    memcpy(buf, tmp, (size_t)n);                    /* module pointer: no lock held */
    return n;
}
/* I2CS-CORE-END */

/* ── SPI ───────────────────────────────────
 *
 * One firmware-owned CS "device" per (host, cs_pin), added lazily on first
 * use of that cs_pin and torn down as a group at spi_bus_teardown, BEFORE
 * spi_bus_free (bus lifecycle). cs_pin == -1 is its own device: the module
 * drives CS itself (CS-timing fuzzing use case).
 *
 * ESPM_SPI_MAX_DEVICES is a bound imposed by this component: the interface
 * only bounds hosts and GPIOs, not the device count per host. Without an
 * explicit "close this CS" syscall, an unbounded device table would let one
 * module grow it forever by cycling cs_pin values; 8 is a placeholder
 * generous enough for CS-fuzzing a small number of targets on one bus. Raise
 * it (or add an explicit close syscall) if a real module needs more.
 */
/* SPI-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#define ESPM_SPI_MAX_DEVICES   8

typedef struct {
    bool                 used;
    int                  cs_pin;
    spi_device_handle_t  handle;
} spi_cs_slot_t;

typedef struct {
    bool          active;
    uint32_t      clock_hz;
    uint8_t       mode;
    spi_cs_slot_t cs[ESPM_SPI_MAX_DEVICES];
} spi_host_state_t;

static spi_host_state_t s_spi[ESPM_BUS_INDEX_MAX];

/* the role of a host, ESPM_ROLE_*, guarded by s_spi_lock[host].
 * ESPM_ROLE_SLAVE is set by spi_slave_init and put back to MASTER ONLY by a
 * successful spi_slave_teardown. spi_bus_teardown reads it to pick the removal
 * (a DIRTY slave host has s_spi[host].active == false and would otherwise be
 * "torn down" with nothing freed, and lost for good). */
static uint8_t s_spi_role[ESPM_BUS_INDEX_MAX];
static int spi_slave_teardown(int host);   /* SPIS-CORE block below */

/* One mutex per host guards s_spi[host] AND the queue/get_trans_result pair
 * (queue_size is 1, so one in-flight transaction per device at a time).
 * Static storage + creation at espm_syscall_init (single-threaded, before any
 * module runs): no lazy-create race. NOTHING a module owns (tx/rx pointers)
 * is ever touched while it is held: a fault on a module pointer while holding
 * it would freeze the host for everyone (same class as a blocking driver removal). */
#ifndef ESPM_SPI_LOCK_TEARDOWN_MS
#define ESPM_SPI_LOCK_TEARDOWN_MS  5000u   /* bounded: never portMAX_DELAY (host tests shorten it) */
#endif
static StaticSemaphore_t  s_spi_lock_buf[ESPM_BUS_INDEX_MAX];
static SemaphoreHandle_t  s_spi_lock[ESPM_BUS_INDEX_MAX];

static void spi_locks_init(void)
{
    for (int i = 0; i < ESPM_BUS_INDEX_MAX; i++)
        if (!s_spi_lock[i])
            s_spi_lock[i] = xSemaphoreCreateMutexStatic(&s_spi_lock_buf[i]);
}

/* Tear down every CS device this bus grew, then free the bus itself
 * (devices first, bus second). Idempotent: a host never brought up returns 0
 * without touching the driver. Called only from espm_bus_driver_delete,
 * i.e. only on a claiming module's task, never from on_module_killed or
 * _finish_teardown. */
static int spi_bus_teardown(int host)
{
    /* a slave host is released by spi_slave_free (and its DMA bounce
     * buffers), not by the master path below. Read unlocked on purpose: the role
     * only changes under the OWNER's init, and a bus is torn down only once DIRTY. */
    if (s_spi_role[host] == ESPM_ROLE_SLAVE) return spi_slave_teardown(host);
    /* Bounded wait: an in-flight transfer returns in bounded time (the SPI
     * master is self-clocked), so 5 s is generous. On failure the bus stays
     * DIRTY/QUARANTINED and the claim is refused - never a blind teardown
     * under a live transaction (that is the use-after-free). */
    if (xSemaphoreTake(s_spi_lock[host],
                       pdMS_TO_TICKS(ESPM_SPI_LOCK_TEARDOWN_MS)) != pdTRUE)
        return -EBUSY;
    int rc = 0;
    if (s_spi[host].active) {
        for (int i = 0; i < ESPM_SPI_MAX_DEVICES; i++) {
            if (!s_spi[host].cs[i].used) continue;
            if (spi_bus_remove_device(s_spi[host].cs[i].handle) != ESP_OK) rc = -EIO;
        }
        if (spi_bus_free((spi_host_device_t)host) != ESP_OK) rc = -EIO;
        memset(&s_spi[host], 0, sizeof(s_spi[host]));
    }
    xSemaphoreGive(s_spi_lock[host]);
    return rc;
}

/* reinit: same contract as uart/i2c bring-up. A module reconfiguring a bus it
 * already holds keeps the driver; refused (-EBUSY) instead of silently
 * reused when it still has CS devices attached, since spi_bus_initialize
 * cannot re-run under them and there is no per-device "renumber" operation -
 * the module must tear its own bus down (unload) and claim fresh. */
static int spi_bring_up(int host, int mosi, int miso, int sclk,
                         uint32_t clock_hz, uint8_t mode, bool reinit)
{
    if (xSemaphoreTake(s_spi_lock[host],
                       pdMS_TO_TICKS(ESPM_SPI_LOCK_TEARDOWN_MS)) != pdTRUE)
        return -EBUSY;
    /* a master init on a host open as a SLAVE is -EBUSY, BEFORE the
     * reinit branch (which would say 0 over a slave driver) and before any
     * bus installation. */
    if (s_spi_role[host] != ESPM_ROLE_MASTER) {
        xSemaphoreGive(s_spi_lock[host]);
        return -EBUSY;
    }
    int rc = 0;
    if (reinit) {
        for (int i = 0; i < ESPM_SPI_MAX_DEVICES; i++)
            if (s_spi[host].cs[i].used) { rc = -EBUSY; break; }
        if (rc == 0) {
            s_spi[host].clock_hz = clock_hz;
            s_spi[host].mode     = mode;
        }
        xSemaphoreGive(s_spi_lock[host]);
        return rc;
    }
    spi_bus_config_t buscfg = {
        .mosi_io_num     = mosi,
        .miso_io_num     = miso,
        .sclk_io_num     = sclk,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = ESPM_SPI_PAYLOAD_MAX,
    };
    esp_err_t e = spi_bus_initialize((spi_host_device_t)host, &buscfg, SPI_DMA_CH_AUTO);
    if (e == ESP_OK) {
        memset(&s_spi[host], 0, sizeof(s_spi[host]));
        s_spi[host].active   = true;
        s_spi[host].clock_hz = clock_hz;
        s_spi[host].mode     = mode;
    } else if (e == ESP_ERR_INVALID_ARG) {
        rc = -EINVAL;   /* host the chip does not have (SPI3 on C3/C6) */
    } else if (e == ESP_ERR_INVALID_STATE) {
        rc = -EBUSY;    /* host already in use; caller's init_result gives the claim back */
    } else {
        rc = espm_install_errno(e);   /* NO_MEM -> -ENOMEM, other -> -EIO; never -1 (== -EPERM) */
    }
    xSemaphoreGive(s_spi_lock[host]);
    return rc;
}

static int wrap_spi_init(int host, int mosi_pin, int miso_pin, int sclk_pin,
                          uint32_t clock_hz, uint8_t mode)
{
    /* Gate first (pin/mode/host-0 checks, claim), configure second - same
     * contract as wrap_uart_init/wrap_i2c_init. */
    bool fresh = false;
    int gate = espm_hw_gate_spi_x(host, mosi_pin, miso_pin, sclk_pin, mode, &fresh);
    if (gate != 0) return gate;
    return espm_hw_init_result(ESPM_BUS_SPI, host, fresh,
                               spi_bring_up(host, mosi_pin, miso_pin, sclk_pin,
                                            clock_hz, mode, !fresh));
}

/* Find (or lazily create) the CS device for this cs_pin on this host. NULL on
 * a full device table or a driver failure; the caller reports -ENOSPC / -EIO.
 * CALLER MUST HOLD s_spi_lock[host]. */
static spi_device_handle_t spi_get_device(int host, int cs_pin)
{
    for (int i = 0; i < ESPM_SPI_MAX_DEVICES; i++)
        if (s_spi[host].cs[i].used && s_spi[host].cs[i].cs_pin == cs_pin)
            return s_spi[host].cs[i].handle;
    int slot = -1;
    for (int i = 0; i < ESPM_SPI_MAX_DEVICES; i++)
        if (!s_spi[host].cs[i].used) { slot = i; break; }
    if (slot < 0) return NULL;
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = s_spi[host].clock_hz,
        .mode           = s_spi[host].mode,
        .spics_io_num   = cs_pin,   /* -1: caller drives CS itself */
        .queue_size     = 1,
    };
    spi_device_handle_t h;
    if (spi_bus_add_device((spi_host_device_t)host, &devcfg, &h) != ESP_OK) return NULL;
    s_spi[host].cs[slot].used   = true;
    s_spi[host].cs[slot].cs_pin = cs_pin;
    s_spi[host].cs[slot].handle = h;
    return h;
}

static int wrap_spi_transfer(int host, int cs_pin, const void *tx, void *rx,
                              size_t len, uint32_t timeout_ms)
{
    int chk = espm_hw_spi_check_transfer(host, cs_pin, len);
    if (chk != 0) return chk;
    if (len == 0) return 0;

    /* Bounce buffers: a module's tx/rx pointer is not guaranteed DMA-safe
     * (PSRAM on S3 needs alignment/cache handling this contract does not
     * push onto the module). Allocated for
     * THIS call only, never retained between calls, so two modules never
     * share one. Module pointers are touched BEFORE the lock (tx -> bounce)
     * and AFTER it (bounce -> rx), never under it. */
    uint8_t *dma_tx = heap_caps_malloc(len, MALLOC_CAP_DMA);
    uint8_t *dma_rx = rx ? heap_caps_malloc(len, MALLOC_CAP_DMA) : NULL;
    if (!dma_tx || (rx && !dma_rx)) {
        if (dma_tx) heap_caps_free(dma_tx);
        if (dma_rx) heap_caps_free(dma_rx);
        return -EAGAIN;
    }
    if (tx) memcpy(dma_tx, tx, len);
    else    memset(dma_tx, 0xFF, len);

    int  rc;
    bool locked = false;

    /* timeout_ms bounds ONLY this acquisition. */
    if (xSemaphoreTake(s_spi_lock[host], pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        rc = -ETIMEDOUT;
        goto out;
    }
    locked = true;

    /* Possession again, now that we own the host: the bus may have been torn
     * down and handed on while we waited. */
    chk = espm_hw_spi_check_transfer(host, cs_pin, len);
    if (chk != 0) { rc = chk; goto out; }
    if (s_spi_role[host] == ESPM_ROLE_SLAVE) { rc = -ENOTSUP; goto out; }   /* a slave host takes no master transfer */
    if (!s_spi[host].active) { rc = -EPERM; goto out; }

    {
        spi_device_handle_t dev = spi_get_device(host, cs_pin);
        if (!dev) {
            rc = -ENOSPC;
        } else {
            spi_transaction_t t;
            memset(&t, 0, sizeof(t));
            t.length    = len * 8;
            t.tx_buffer = dma_tx;
            t.rx_buffer = dma_rx;
            esp_err_t err = spi_device_queue_trans(dev, &t, pdMS_TO_TICKS(timeout_ms));
            if (err == ESP_ERR_TIMEOUT) {
                rc = -ETIMEDOUT;          /* not enqueued: nothing in flight */
            } else if (err != ESP_OK) {
                rc = espm_errno_from_idf(err);   /* not enqueued: nothing in flight; never -1 */
            } else {
                /* ENQUEUED: the driver (DMA) now owns t, dma_tx and dma_rx.
                 * Wait for completion with NO timeout. The master is
                 * self-clocked, so the transaction always comes back in
                 * bounded time; a timeout here would return with the DMA
                 * still writing into a freed buffer and a dead stack frame
                 * (use-after-free). Nothing below frees or unwinds before
                 * get_trans_result returns. */
                spi_transaction_t *rtrans;
                err = spi_device_get_trans_result(dev, &rtrans, portMAX_DELAY);
                rc = (err == ESP_OK) ? 0 : -EIO;
            }
        }
    }

out:
    if (locked) xSemaphoreGive(s_spi_lock[host]);
    if (rc == 0 && rx) memcpy(rx, dma_rx, len);   /* module pointer: lock released */
    heap_caps_free(dma_tx);
    if (dma_rx) heap_caps_free(dma_rx);
    return rc;
}
/* SPI-CORE-END */

/* ── SPI slave ───────────────────────────────────────────────────────
 * Same host
 * entry as the master (ESPM_BUS_SPI, host), role in s_spi_role[host] (SPI-CORE
 * above), everything under s_spi_lock[host]. ONE transaction at a time: arm,
 * then poll_result. The bounce buffers belong to the HOST STATE, not to a call:
 * the transaction survives spi_slave_arm and waits for an external master for as
 * long as it likes, so a per-call buffer freed at return would be a DMA into
 * freed memory. They are freed (a) by poll_result once the result is copied out,
 * (b) by spi_slave_teardown AFTER spi_slave_free succeeded, and (c) LEAKED ON
 * PURPOSE when spi_slave_free failed (a DMA may still be writing: bounded leak,
 * 2 x 4100 bytes, against a use-after-free in hardware).
 * Frame-length safety: the driver is armed with round_up_4(cap) + 4 bytes (a
 * SENTINEL word beyond the announced capacity) and the TX bounce is 0xFF past
 * tx_len, so a master that clocks more than cap is seen as more than cap EVEN IF
 * the bit counter saturates at the armed length. -EOVERFLOW iff trans_len / 8 is
 * over cap; -EPROTO for a frame cut inside a byte.
 * Waiting for the result is OUTSIDE the lock (it waits for the external master up
 * to 5 s and would fail a teardown's bounded take). No module pointer is read or
 * written under the lock, and no semaphore/queue handle lives in s_spis (memset). */
/* SPIS-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#define ESPM_SPIS_SENTINEL   4u     /* bytes armed beyond max(tx_len, rx_capacity), rounded to a word */
#define ESPM_SPIS_IDLE       0
#define ESPM_SPIS_ARMED      1

typedef struct {
    bool                    active;
    int                     mosi, miso, sclk, cs;
    uint8_t                 mode;
    uint8_t                 phase;          /* ESPM_SPIS_IDLE / _ARMED */
    bool                    polling;        /* a poll_result is in its (unlocked) wait: a 2nd poller gets -EBUSY */
    spi_slave_transaction_t trans;          /* must outlive the call: the driver holds it while armed */
    uint8_t                *dma_tx, *dma_rx;
    size_t                  rx_cap, xfer_cap;   /* xfer_cap = max(tx_len, rx_capacity) */
} spi_slave_state_t;

static spi_slave_state_t s_spis[ESPM_BUS_INDEX_MAX];

/* ESP32 classic slave, DMA, modes 0/2: the IDF driver (spi_ll_slave_set_mode) moves
 * the clock phase to dodge a silicon DMA issue, "which will cause slave output to
 * appear at most half a spi clock before". Measured on silicon: the master sees the
 * MISO stream ONE BIT EARLY, i.e. master_bits = stream[1..], so a served x reads
 * (x << 1) | pad. The fix is FRAMING, not value arithmetic: the whole armed stream
 * moves one bit later (a leading dummy bit = 1, the idle level), so the master's
 * window [1..n] is the module's bytes exactly. The bit that falls off the end is
 * always padding (every armed buffer ends in the 0xFF sentinel word, so tx data
 * can never reach the last bit). Applied to the WHOLE buffer: shifting only the
 * first word would drop tx[0] bit 0 and read back (x | 1) for even values. */
static void __attribute__((unused)) spis_shift_tx_right1(uint8_t *buf, size_t n)
{
    unsigned carry = 1u;                       /* the leading dummy bit: idle level */
    for (size_t i = 0; i < n; i++) {
        unsigned next = buf[i] & 1u;
        buf[i] = (uint8_t)((buf[i] >> 1) | (carry << 7));
        carry = next;
    }
}

/* CPHA=1 (modes 1/3) is broken on the classic ESP32 slave (-EPROTO, 3 of 4 bytes
 * clocked, measured): refused up front. Other chips: accepted, unmeasured. */
static bool spis_mode_supported(uint8_t mode)
{
#if CONFIG_IDF_TARGET_ESP32
    return mode == 0 || mode == 2;
#else
    (void)mode;
    return true;
#endif
}

/* spi_slave_free FIRST, the bounce buffers only if it succeeded. Failure ->
 * -EIO (the registry QUARANTINES the host), state and bounce left as they are. */
static int spi_slave_teardown(int host)
{
    if (host < 0 || host >= ESPM_BUS_INDEX_MAX) return 0;
    if (xSemaphoreTake(s_spi_lock[host], pdMS_TO_TICKS(ESPM_SPI_LOCK_TEARDOWN_MS)) != pdTRUE)
        return -EBUSY;
    int rc = 0;
    spi_slave_state_t *s = &s_spis[host];
    if (s->active) {
        if (spi_slave_free((spi_host_device_t)host) != ESP_OK) {
            rc = -EIO;   /* bounce buffers LEAKED on purpose: a DMA may still write into them */
        } else {
            if (s->dma_tx) heap_caps_free(s->dma_tx);
            if (s->dma_rx) heap_caps_free(s->dma_rx);
        }
    }
    if (rc == 0) {
        memset(s, 0, sizeof(*s));
        s_spi_role[host] = ESPM_ROLE_MASTER;
    }
    xSemaphoreGive(s_spi_lock[host]);
    return rc;
}

/* identical parameters -> 0 with nothing touched, different ones (or a master
 * already open on the host) -> -EBUSY, both BEFORE any spi_slave_initialize. */
static int spi_slave_bring_up(int host, int mosi, int miso, int sclk, int cs, uint8_t mode)
{
    if (!spis_mode_supported(mode)) return -ENOTSUP;   /* first thing: before the lock, before the driver is touched */
    if (xSemaphoreTake(s_spi_lock[host], pdMS_TO_TICKS(ESPM_SPI_LOCK_TEARDOWN_MS)) != pdTRUE)
        return -EBUSY;
    int rc = 0;
    spi_slave_state_t *s = &s_spis[host];
    if (s_spi_role[host] == ESPM_ROLE_SLAVE) {
        rc = (s->mosi == mosi && s->miso == miso && s->sclk == sclk &&
              s->cs == cs && s->mode == mode) ? 0 : -EBUSY;
        xSemaphoreGive(s_spi_lock[host]);
        return rc;
    }
    if (s_spi[host].active) {   /* a master already runs here */
        xSemaphoreGive(s_spi_lock[host]);
        return -EBUSY;
    }
    spi_bus_config_t bus = {
        .mosi_io_num     = mosi,
        .miso_io_num     = miso,
        .sclk_io_num     = sclk,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = ESPM_SPI_PAYLOAD_MAX + ESPM_SPIS_SENTINEL,
    };
    spi_slave_interface_config_t sl = {
        .spics_io_num = cs,
        .flags        = 0,
        .queue_size   = 1,
        .mode         = mode,
    };
    esp_err_t e = spi_slave_initialize((spi_host_device_t)host, &bus, &sl, SPI_DMA_CH_AUTO);
    if (e == ESP_OK) {
        memset(s, 0, sizeof(*s));
        s->active = true; s->mosi = mosi; s->miso = miso; s->sclk = sclk; s->cs = cs; s->mode = mode;
        s_spi_role[host] = ESPM_ROLE_SLAVE;
    } else {
        /* INVALID_ARG: a host the chip lacks (SPI3 on c3/c6); INVALID_STATE: already
         * taken inside the firmware. The caller's init_result gives a fresh claim back. */
        rc = (e == ESP_ERR_INVALID_ARG)   ? -EINVAL
           : (e == ESP_ERR_INVALID_STATE) ? -EBUSY
           : (e == ESP_ERR_NO_MEM)        ? -ENOMEM : -EIO;
    }
    xSemaphoreGive(s_spi_lock[host]);
    return rc;
}

static int wrap_spi_slave_init(int host, int mosi_pin, int miso_pin, int sclk_pin,
                               int cs_pin, uint8_t mode)
{
    bool fresh = false;
    int gate = espm_hw_gate_spi_slave_x(host, mosi_pin, miso_pin, sclk_pin, cs_pin, mode, &fresh);
    if (gate != 0) return gate;
    return espm_hw_init_result(ESPM_BUS_SPI, host, fresh,
                               spi_slave_bring_up(host, mosi_pin, miso_pin, sclk_pin, cs_pin, mode));
}

/* Posts ONE transaction. 0 = it is in the driver. The module's tx is copied into
 * the bounce BEFORE the lock; the bounce is then handed to the host state. */
static int wrap_spi_slave_arm(int host, const void *tx, size_t tx_len, size_t rx_capacity)
{
    int chk = espm_hw_io_check(ESPM_BUS_SPI, host);
    if (chk != 0) return chk;
    if (tx_len == 0 && rx_capacity == 0) return -EINVAL;
    if (tx_len > 0 && !tx) return -EINVAL;
    size_t cap = tx_len > rx_capacity ? tx_len : rx_capacity;
    if (cap > ESPM_SPI_PAYLOAD_MAX) return -EINVAL;
    size_t armed = ((cap + 3u) & ~(size_t)3u) + ESPM_SPIS_SENTINEL;   /* sentinel word past cap */
    uint8_t *dma_tx = heap_caps_malloc(armed, MALLOC_CAP_DMA);
    uint8_t *dma_rx = heap_caps_malloc(armed, MALLOC_CAP_DMA);
    if (!dma_tx || !dma_rx) {
        if (dma_tx) heap_caps_free(dma_tx);
        if (dma_rx) heap_caps_free(dma_rx);
        return -EAGAIN;
    }
    memset(dma_tx, 0xFF, armed);                    /* 0xFF past tx_len, sentinel included */
    if (tx_len) memcpy(dma_tx, tx, tx_len);         /* module pointer: no lock held */
#if CONFIG_IDF_TARGET_ESP32
    spis_shift_tx_right1(dma_tx, armed);            /* classic MISO launches 1 bit early: see helper */
#endif
    memset(dma_rx, 0, armed);

    int rc;
    if (xSemaphoreTake(s_spi_lock[host], pdMS_TO_TICKS(ESPM_SPI_LOCK_TEARDOWN_MS)) != pdTRUE) {
        rc = -EAGAIN;
    } else {
        spi_slave_state_t *s = &s_spis[host];
        chk = espm_hw_io_check(ESPM_BUS_SPI, host);   /* possession again, lock is ours */
        if (chk != 0)                                { rc = chk; }
        else if (s_spi_role[host] != ESPM_ROLE_SLAVE) { rc = -ENOTSUP; }
        else if (s->phase != ESPM_SPIS_IDLE)          { rc = -EBUSY; }   /* no queue: one at a time */
        else {
            memset(&s->trans, 0, sizeof(s->trans));
            s->trans.length    = armed * 8u;
            s->trans.tx_buffer = dma_tx;
            s->trans.rx_buffer = dma_rx;
            esp_err_t e = spi_slave_queue_trans((spi_host_device_t)host, &s->trans, 0);
            if (e == ESP_OK) {
                s->dma_tx = dma_tx; s->dma_rx = dma_rx;
                s->rx_cap = rx_capacity; s->xfer_cap = cap;
                s->phase = ESPM_SPIS_ARMED;
                rc = 0;
            } else {
                rc = (e == ESP_ERR_TIMEOUT) ? -EAGAIN : -EIO;
            }
        }
        xSemaphoreGive(s_spi_lock[host]);
    }
    if (rc != 0) { heap_caps_free(dma_tx); heap_caps_free(dma_rx); }   /* never queued: safe to free */
    return rc;
}

static void spis_polling_clear(int host)
{
    if (xSemaphoreTake(s_spi_lock[host], pdMS_TO_TICKS(ESPM_SPI_LOCK_TEARDOWN_MS)) == pdTRUE) {
        s_spis[host].polling = false;
        xSemaphoreGive(s_spi_lock[host]);
    }
}

static int wrap_spi_slave_poll_result(int host, void *rx_buf, size_t rx_max,
                                      size_t *out_len, uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_SPI, host);
    if (chk != 0) return chk;
    if (!out_len || timeout_ms > ESPM_HW_TIMEOUT_MAX_MS) return -EINVAL;

    /* 1. state snapshot. Nothing is consumed on any refusal below. */
    if (xSemaphoreTake(s_spi_lock[host], pdMS_TO_TICKS(ESPM_SPI_LOCK_TEARDOWN_MS)) != pdTRUE)
        return -EAGAIN;
    spi_slave_state_t *s = &s_spis[host];
    size_t cap = 0;
    int rc = 0;
    chk = espm_hw_io_check(ESPM_BUS_SPI, host);   /* possession again, lock is ours */
    if (chk != 0)                                 rc = chk;
    else if (s_spi_role[host] != ESPM_ROLE_SLAVE) rc = -ENOTSUP;
    else if (s->phase != ESPM_SPIS_ARMED)         rc = -ENOENT;
    else if (s->rx_cap > 0 && !rx_buf)            rc = -EINVAL;
    else if (rx_max < s->rx_cap)                  rc = -EINVAL;
    else if (s->polling)                          rc = -EBUSY;   /* one poller per host, serialised */
    else { cap = s->rx_cap; s->polling = true; }
    xSemaphoreGive(s_spi_lock[host]);
    if (rc != 0) return rc;

    uint8_t *tmp = NULL;
    if (cap > 0) {
        tmp = malloc(cap);
        if (!tmp) { spis_polling_clear(host); return -EAGAIN; }   /* still armed, nothing consumed: retry */
    }

    /* 2. the wait, OUTSIDE the lock. A timeout leaves the transaction armed. */
    spi_slave_transaction_t *rt = NULL;
    esp_err_t e = spi_slave_get_trans_result((spi_host_device_t)host, &rt, pdMS_TO_TICKS(timeout_ms));
    if (e != ESP_OK) {
        free(tmp);
        spis_polling_clear(host);
        return (e == ESP_ERR_TIMEOUT) ? -ETIMEDOUT : -EIO;
    }

    /* 3. the frame is complete: decide, copy into the internal tmp, free the bounce. */
    size_t copy_n = 0, outn = 0;
    if (xSemaphoreTake(s_spi_lock[host], pdMS_TO_TICKS(ESPM_SPI_LOCK_TEARDOWN_MS)) != pdTRUE) {
        free(tmp);
        spis_polling_clear(host);   /* best effort: teardown's memset clears it anyway */
        return -EAGAIN;   /* [limit] result consumed, state stays ARMED until teardown: see report */
    }
    chk = espm_hw_io_check(ESPM_BUS_SPI, host);
    if (chk != 0) {
        rc = chk;
    } else if (s->phase != ESPM_SPIS_ARMED || s_spi_role[host] != ESPM_ROLE_SLAVE || s->rx_cap != cap) {
        rc = -EPERM;   /* torn down / re-armed behind our back: tmp was sized for another capacity */
    } else {
        size_t bits   = s->trans.trans_len;
        size_t nbytes = bits / 8u;
        copy_n = nbytes < s->rx_cap ? nbytes : s->rx_cap;
        if (tmp && copy_n) memcpy(tmp, s->dma_rx, copy_n);
        /* over capacity: nbytes > xfer_cap >= rx_cap, so copy_n is already rx_cap */
        if (nbytes > s->xfer_cap)  { rc = -EOVERFLOW; outn = s->rx_cap; }
        else if (bits % 8u)        { rc = -EPROTO;    outn = nbytes; }
        else                       { rc = 0;          outn = nbytes; }
        heap_caps_free(s->dma_tx); heap_caps_free(s->dma_rx);
        s->dma_tx = s->dma_rx = NULL;
        s->phase = ESPM_SPIS_IDLE;
    }
    s->polling = false;
    xSemaphoreGive(s_spi_lock[host]);

    /* 4. module pointers, lock released. */
    if (rc == 0 || rc == -EOVERFLOW || rc == -EPROTO) {
        if (tmp && copy_n) memcpy(rx_buf, tmp, copy_n);
        *out_len = outn;
    }
    free(tmp);
    return rc;
}
/* SPIS-CORE-END */

/* ── ADC ───────────────────────────────────────────────────────────
 * adc_read_mv is the
 * voltage guard of the JTAG module (it reads the target's VTREF before
 * arming), so the one rule here is: NEVER hand back a number that looks like
 * a voltage and is not one. Concretely:
 *   - no calibration (eFuse not burnt, or on the classic ESP32 only the
 *     default-Vref fallback): adc_init returns 1 and adc_read_mv returns
 *     -ENOTSUP. The default-Vref estimate is deliberately not used.
 *   - raw code at full scale (saturated input): -ERANGE, not "4095 -> 3100 mV".
 * Ownership: the UNIT (bus table, ESPM_BUS_ADC, unit - 1) plus ESPM_RES_ADC on
 * the module. The unit handle and the per-channel calibration handles are
 * removed at the NEXT CLAIM (adc_bus_teardown via espm_bus_driver_delete), on
 * the claiming module's task, never on the dispatcher or the panic path.
 * Not verified on hardware: reading a known voltage, ADC2+WiFi on the classic ESP32, and
 * eFuse-less silicon: to be measured with a DAC -> ADC loop.
 */
/* ADC-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
typedef struct {
    bool              cfg;
    adc_cali_handle_t cali;     /* NULL: no calibration for this channel+atten */
} adc_chan_state_t;

typedef struct {
    adc_oneshot_unit_handle_t h;            /* NULL: driver not installed */
    adc_chan_state_t          ch[ESPM_ADC_CH_MAX];
} adc_unit_state_t;

static adc_unit_state_t s_adc[ESPM_ADC_UNITS];

#ifndef ESPM_ADC_LOCK_MS
#define ESPM_ADC_LOCK_MS  2000u   /* bounded: never portMAX_DELAY */
#endif
static StaticSemaphore_t s_adc_lock_buf;
static SemaphoreHandle_t s_adc_lock;

static void adc_locks_init(void)
{
    if (!s_adc_lock) s_adc_lock = xSemaphoreCreateMutexStatic(&s_adc_lock_buf);
}

/* Build the calibration scheme for (unit, channel, atten). 0 + *out set, or
 * -1 with *out NULL: no usable calibration. Any failure means "none", never a
 * fallback estimate. */
static int adc_cali_make(int unit, int channel, int atten, adc_cali_handle_t *out)
{
    *out = NULL;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cc = {
        .unit_id  = (adc_unit_t)(unit - 1),
        .chan     = (adc_channel_t)channel,
        .atten    = (adc_atten_t)atten,
        .bitwidth = ADC_BITWIDTH_12,
    };
    /* ESP_ERR_NOT_SUPPORTED = eFuse calibration bits not burnt */
    return (adc_cali_create_scheme_curve_fitting(&cc, out) == ESP_OK && *out) ? 0 : (*out = NULL, -1);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    /* The line-fitting scheme happily builds on the default Vref (1100 mV
     * guess) when no eFuse value exists: refuse that case explicitly. */
    adc_cali_line_fitting_efuse_val_t ev;
    if (adc_cali_scheme_line_fitting_check_efuse(&ev) != ESP_OK ||
        ev == ADC_CALI_LINE_FITTING_EFUSE_VAL_DEFAULT_VREF) return -1;
    adc_cali_line_fitting_config_t lc = {
        .unit_id  = (adc_unit_t)(unit - 1),
        .atten    = (adc_atten_t)atten,
        .bitwidth = ADC_BITWIDTH_12,
    };
    return (adc_cali_create_scheme_line_fitting(&lc, out) == ESP_OK && *out) ? 0 : (*out = NULL, -1);
#else
    (void)unit; (void)channel; (void)atten;
    return -1;
#endif
}

static void adc_cali_drop(adc_cali_handle_t c)
{
    if (!c) return;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_delete_scheme_curve_fitting(c);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_delete_scheme_line_fitting(c);
#endif
}

/* CALLER HOLDS s_adc_lock. Removes calibrations, then the unit handle. */
static int adc_unit_drop_locked(int idx)
{
    int rc = 0;
    for (int c = 0; c < ESPM_ADC_CH_MAX; c++) adc_cali_drop(s_adc[idx].ch[c].cali);
    if (s_adc[idx].h && adc_oneshot_del_unit(s_adc[idx].h) != ESP_OK) rc = -1;
    memset(&s_adc[idx], 0, sizeof(s_adc[idx]));
    return rc;
}

/* Driver removal for a unit handed on (DIRTY -> claim), claiming task only.
 * Idempotent: a unit never brought up returns 0 without touching the driver. */
static int adc_bus_teardown(int idx)
{
    if (idx < 0 || idx >= ESPM_ADC_UNITS) return 0;
    if (xSemaphoreTake(s_adc_lock, pdMS_TO_TICKS(ESPM_ADC_LOCK_MS)) != pdTRUE)
        return -1;
    int rc = adc_unit_drop_locked(idx);
    xSemaphoreGive(s_adc_lock);
    return rc;
}

/* Returns 0 (calibrated), 1 (ready, no calibration) or -errno. A unit handle
 * created by THIS call is deleted again when the channel cannot be set up, so
 * a failure leaves nothing installed (the caller then gives the claim back). */
static int adc_bring_up(int unit, int channel, int atten)
{
    int idx = unit - 1;
    if (xSemaphoreTake(s_adc_lock, pdMS_TO_TICKS(ESPM_ADC_LOCK_MS)) != pdTRUE)
        return -EBUSY;
    int rc = 0;
    bool created = false;
    if (!s_adc[idx].h) {
        adc_oneshot_unit_init_cfg_t uc = {
            .unit_id  = (adc_unit_t)idx,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        esp_err_t e = adc_oneshot_new_unit(&uc, &s_adc[idx].h);
        if (e != ESP_OK) {
            s_adc[idx].h = NULL;
            rc = (e == ESP_ERR_INVALID_STATE) ? -EBUSY      /* unit used elsewhere in the firmware */
               : (e == ESP_ERR_INVALID_ARG)   ? -EINVAL
               : (e == ESP_ERR_NO_MEM)        ? -ENOMEM : -EIO;
            xSemaphoreGive(s_adc_lock);
            return rc;
        }
        created = true;
    }
    adc_oneshot_chan_cfg_t cc = { .atten = (adc_atten_t)atten, .bitwidth = ADC_BITWIDTH_12 };
    esp_err_t e = adc_oneshot_config_channel(s_adc[idx].h, (adc_channel_t)channel, &cc);
    if (e != ESP_OK) {
        rc = (e == ESP_ERR_INVALID_ARG) ? -EINVAL : -EIO;
        if (created) adc_unit_drop_locked(idx);
    } else {
        /* (Re)configuring a channel drops its old calibration first: the
         * atten may have changed and a stale scheme would mis-scale. */
        adc_cali_drop(s_adc[idx].ch[channel].cali);
        adc_cali_handle_t cali = NULL;
        rc = (adc_cali_make(unit, channel, atten, &cali) == 0) ? 0 : 1;
        s_adc[idx].ch[channel].cfg  = true;
        s_adc[idx].ch[channel].cali = cali;
    }
    xSemaphoreGive(s_adc_lock);
    return rc;
}

static int wrap_adc_init(int unit, int channel, int atten)
{
    /* Gate first (range, forbidden pin, unit claim), driver second. */
    bool fresh = false;
    int gate = espm_hw_gate_adc_x(unit, channel, atten, &fresh);
    if (gate != 0) return gate;
    int r = adc_bring_up(unit, channel, atten);
    /* 1 = "ready, uncalibrated" is a success: only a negative result gives
     * back a claim this call took. */
    int fin = espm_hw_init_result(ESPM_BUS_ADC, unit - 1, fresh, r < 0 ? r : 0);
    if (fin != 0) return fin;
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_ADC);
    return r;
}

/* mv: false = raw code, true = calibrated millivolts. */
static int adc_read_common(int unit, int channel, bool mv)
{
    int chk = espm_hw_adc_check_read(unit, channel);
    if (chk != 0) return chk;
    int idx = unit - 1;
    if (xSemaphoreTake(s_adc_lock, pdMS_TO_TICKS(ESPM_ADC_LOCK_MS)) != pdTRUE)
        return -EAGAIN;
    int rc;
    /* Possession again, now that the lock is ours: the unit may have been
     * torn down and handed on while we waited. */
    chk = espm_hw_adc_check_read(unit, channel);
    if (chk != 0) {
        rc = chk;
    } else if (!s_adc[idx].h || !s_adc[idx].ch[channel].cfg) {
        rc = -ENODEV;
    } else if (mv && !s_adc[idx].ch[channel].cali) {
        rc = -ENOTSUP;
    } else {
        int raw = 0;
        esp_err_t e = adc_oneshot_read(s_adc[idx].h, (adc_channel_t)channel, &raw);
        if (e == ESP_ERR_TIMEOUT) {
            rc = -EAGAIN;                     /* ADC2 busy (WiFi): retry */
        } else if (e != ESP_OK || raw < 0 || raw > ESPM_ADC_RAW_MAX) {
            rc = -EIO;
        } else if (!mv) {
            rc = raw;
        } else if (raw >= ESPM_ADC_RAW_MAX) {
            rc = -ERANGE;                     /* saturated: no honest mV value */
        } else {
            int v = 0;
            if (adc_cali_raw_to_voltage(s_adc[idx].ch[channel].cali, raw, &v) != ESP_OK) rc = -EIO;
            else rc = v < 0 ? 0 : v;          /* fit offset below 0: clamp */
        }
    }
    xSemaphoreGive(s_adc_lock);
    return rc;
}

static int wrap_adc_read_raw(int unit, int channel) { return adc_read_common(unit, channel, false); }
static int wrap_adc_read_mv(int unit, int channel)  { return adc_read_common(unit, channel, true); }
/* ADC-CORE-END */

/* ── TWAI / CAN ────────────────────────────────────────────────────
 * Possession: the
 * controller (ESPM_BUS_TWAI, index = controller) plus ESPM_RES_TWAI. The
 * driver is installed AND started in NORMAL mode with an accept-all filter.
 * The silence of a node that fell off the bus must never read as a calm bus:
 * twai_send and a timed-out twai_recv answer -ENETDOWN unless the controller
 * is RUNNING. twai_send returning 0 means QUEUED, never delivered.
 * twai_driver_uninstall_v2 lives ONLY in twai_bus_teardown_locked, reached
 * from espm_bus_driver_delete at the claim of a DIRTY controller, on the
 * claimer's task. Never the dispatcher, never the panic path: unloading a
 * module clears ESPM_RES_TWAI and marks the controller DIRTY, it removes no driver.
 * D-TWAI-1 (accepted): a DIRTY controller stays installed in NORMAL mode, so it
 * keeps ACKing frames of an external bus until its next claim.
 * Locks: one for TX side (send/status/recover), one for RX side (recv), so a
 * listener thread does not block a sender of the same module; teardown and
 * init take both (rx first, then tx). Module pointers are never touched while
 * a lock is held. */
/* TWAI-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
_Static_assert(TWAI_STATE_STOPPED == ESPM_TWAI_STATE_STOPPED &&
               TWAI_STATE_RUNNING == ESPM_TWAI_STATE_RUNNING &&
               TWAI_STATE_BUS_OFF == ESPM_TWAI_STATE_BUS_OFF &&
               TWAI_STATE_RECOVERING == ESPM_TWAI_STATE_RECOVERING,
               "ESPM_TWAI_STATE_* must equal the IDF twai_state_t values");

#ifndef ESPM_TWAI_LOCK_MS
#define ESPM_TWAI_LOCK_MS           2000u   /* bounded: never portMAX_DELAY */
#endif
#ifndef ESPM_TWAI_TEARDOWN_LOCK_MS
#define ESPM_TWAI_TEARDOWN_LOCK_MS  5000u
#endif
#define ESPM_TWAI_RECOVER_WAIT_MS   2000u   /* 128 x 11 bits: 1.4 s at the slowest preset */
#define ESPM_TWAI_RECOVER_POLL_MS   10u
#define ESPM_TWAI_TX_QUEUE          5u
#define ESPM_TWAI_RX_QUEUE          16u

typedef struct {
    twai_handle_t h;        /* NULL: driver not installed */
    bool          up;
    int           tx_pin, rx_pin;
    uint32_t      bps;
} twai_ctl_t;

static twai_ctl_t s_twai[ESPM_TWAI_CONTROLLERS];
static StaticSemaphore_t s_twai_txl_buf[ESPM_TWAI_CONTROLLERS];
static StaticSemaphore_t s_twai_rxl_buf[ESPM_TWAI_CONTROLLERS];
static SemaphoreHandle_t s_twai_txl[ESPM_TWAI_CONTROLLERS];
static SemaphoreHandle_t s_twai_rxl[ESPM_TWAI_CONTROLLERS];

static void twai_locks_init(void)
{
    for (int i = 0; i < ESPM_TWAI_CONTROLLERS; i++) {
        if (!s_twai_txl[i]) s_twai_txl[i] = xSemaphoreCreateMutexStatic(&s_twai_txl_buf[i]);
        if (!s_twai_rxl[i]) s_twai_rxl[i] = xSemaphoreCreateMutexStatic(&s_twai_rxl_buf[i]);
    }
}

/* Both locks, always rx then tx. */
static bool twai_lock_both(int c, uint32_t ms)
{
    if (xSemaphoreTake(s_twai_rxl[c], pdMS_TO_TICKS(ms)) != pdTRUE) return false;
    if (xSemaphoreTake(s_twai_txl[c], pdMS_TO_TICKS(ms)) != pdTRUE) {
        xSemaphoreGive(s_twai_rxl[c]);
        return false;
    }
    return true;
}
static void twai_unlock_both(int c)
{
    xSemaphoreGive(s_twai_txl[c]);
    xSemaphoreGive(s_twai_rxl[c]);
}

/* bitrate -> IDF timing preset. 0 + *t, -EINVAL (not one of the 14 ABI values)
 * or -ENOTSUP (an ABI value without a preset on THIS target, e.g. 1K/5K/10K on
 * the classic ESP32). Each preset is behind its own #ifdef: the IDF defines
 * them conditionally and a missing one must not break the build. */
static int twai_timing_pick(uint32_t bps, twai_timing_config_t *t)
{
    switch (bps) {
#ifdef TWAI_TIMING_CONFIG_1KBITS
    case 1000:    { twai_timing_config_t x = TWAI_TIMING_CONFIG_1KBITS();    *t = x; return 0; }
#else
    case 1000:    return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_5KBITS
    case 5000:    { twai_timing_config_t x = TWAI_TIMING_CONFIG_5KBITS();    *t = x; return 0; }
#else
    case 5000:    return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_10KBITS
    case 10000:   { twai_timing_config_t x = TWAI_TIMING_CONFIG_10KBITS();   *t = x; return 0; }
#else
    case 10000:   return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_12_5KBITS
    case 12500:   { twai_timing_config_t x = TWAI_TIMING_CONFIG_12_5KBITS(); *t = x; return 0; }
#else
    case 12500:   return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_16KBITS
    case 16000:   { twai_timing_config_t x = TWAI_TIMING_CONFIG_16KBITS();   *t = x; return 0; }
#else
    case 16000:   return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_20KBITS
    case 20000:   { twai_timing_config_t x = TWAI_TIMING_CONFIG_20KBITS();   *t = x; return 0; }
#else
    case 20000:   return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_25KBITS
    case 25000:   { twai_timing_config_t x = TWAI_TIMING_CONFIG_25KBITS();   *t = x; return 0; }
#else
    case 25000:   return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_50KBITS
    case 50000:   { twai_timing_config_t x = TWAI_TIMING_CONFIG_50KBITS();   *t = x; return 0; }
#else
    case 50000:   return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_100KBITS
    case 100000:  { twai_timing_config_t x = TWAI_TIMING_CONFIG_100KBITS();  *t = x; return 0; }
#else
    case 100000:  return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_125KBITS
    case 125000:  { twai_timing_config_t x = TWAI_TIMING_CONFIG_125KBITS();  *t = x; return 0; }
#else
    case 125000:  return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_250KBITS
    case 250000:  { twai_timing_config_t x = TWAI_TIMING_CONFIG_250KBITS();  *t = x; return 0; }
#else
    case 250000:  return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_500KBITS
    case 500000:  { twai_timing_config_t x = TWAI_TIMING_CONFIG_500KBITS();  *t = x; return 0; }
#else
    case 500000:  return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_800KBITS
    case 800000:  { twai_timing_config_t x = TWAI_TIMING_CONFIG_800KBITS();  *t = x; return 0; }
#else
    case 800000:  return -ENOTSUP;
#endif
#ifdef TWAI_TIMING_CONFIG_1MBITS
    case 1000000: { twai_timing_config_t x = TWAI_TIMING_CONFIG_1MBITS();    *t = x; return 0; }
#else
    case 1000000: return -ENOTSUP;
#endif
    default:      return -EINVAL;
    }
}

/* CALLER HOLDS BOTH LOCKS. The ONLY place twai_driver_uninstall_v2 is called.
 * RUNNING -> stop; RECOVERING -> wait for the end of the recovery (bounded);
 * then uninstall. Any failure -> -EIO (the registry then QUARANTINES the bus). */
static int twai_bus_teardown_locked(int c)
{
    if (!s_twai[c].h) { memset(&s_twai[c], 0, sizeof(s_twai[c])); return 0; }
    twai_handle_t h = s_twai[c].h;
    twai_status_info_t si;
    if (twai_get_status_info_v2(h, &si) != ESP_OK) return -EIO;
    if (si.state == TWAI_STATE_RECOVERING) {
        bool done = false;
        for (uint32_t w = 0; w < ESPM_TWAI_RECOVER_WAIT_MS; w += ESPM_TWAI_RECOVER_POLL_MS) {
            vTaskDelay(pdMS_TO_TICKS(ESPM_TWAI_RECOVER_POLL_MS));
            if (twai_get_status_info_v2(h, &si) != ESP_OK) return -EIO;
            if (si.state != TWAI_STATE_RECOVERING) { done = true; break; }
        }
        if (!done) return -EIO;
    }
    if (si.state == TWAI_STATE_RUNNING && twai_stop_v2(h) != ESP_OK) return -EIO;
    if (twai_driver_uninstall_v2(h) != ESP_OK) return -EIO;
    memset(&s_twai[c], 0, sizeof(s_twai[c]));
    return 0;
}

/* Driver removal for a controller handed on (DIRTY -> claim), claiming task
 * only. Idempotent: a controller never brought up returns 0. */
static int twai_bus_teardown(int c)
{
    if (c < 0 || c >= ESPM_TWAI_CONTROLLERS) return 0;
    if (!twai_lock_both(c, ESPM_TWAI_TEARDOWN_LOCK_MS)) return -EBUSY;
    int rc = twai_bus_teardown_locked(c);
    twai_unlock_both(c);
    return rc;
}

/* reinit (this module already holds the controller): identical parameters -> 0
 * with nothing touched, different ones -> -EBUSY (reinstalling under a task
 * blocked in twai_recv would free its queue under it). */
static int twai_bring_up(int c, int tx, int rx, uint32_t bps,
                         const twai_timing_config_t *tim, bool reinit)
{
    if (!twai_lock_both(c, ESPM_TWAI_LOCK_MS)) return -EBUSY;
    int rc = 0;
    if (reinit && s_twai[c].up) {
        rc = (s_twai[c].tx_pin == tx && s_twai[c].rx_pin == rx && s_twai[c].bps == bps) ? 0 : -EBUSY;
        twai_unlock_both(c);
        return rc;
    }
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT_V2(c, tx, rx, TWAI_MODE_NORMAL);
    g.tx_queue_len = ESPM_TWAI_TX_QUEUE;
    g.rx_queue_len = ESPM_TWAI_RX_QUEUE;
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    twai_handle_t h = NULL;
    esp_err_t e = twai_driver_install_v2(&g, tim, &f, &h);
    if (e != ESP_OK) {
        /* INVALID_STATE: the controller is in use elsewhere in the firmware */
        rc = (e == ESP_ERR_INVALID_STATE) ? -EBUSY
           : (e == ESP_ERR_NO_MEM)        ? -ENOMEM
           : (e == ESP_ERR_INVALID_ARG)   ? -EINVAL : -EIO;
        twai_unlock_both(c);
        return rc;
    }
    s_twai[c].h = h; s_twai[c].up = true;
    s_twai[c].tx_pin = tx; s_twai[c].rx_pin = rx; s_twai[c].bps = bps;
    if (twai_start_v2(h) != ESP_OK) {
        /* our own, never-used driver: remove it here so a failed init leaves
         * nothing installed (not measured: if this removal itself fails the claim is
         * given back with the driver still in) */
        twai_bus_teardown_locked(c);
        rc = -EIO;
    }
    twai_unlock_both(c);
    return rc;
}

static int wrap_twai_init(int controller, int tx_pin, int rx_pin, uint32_t bitrate_bps)
{
    twai_timing_config_t tim;
    memset(&tim, 0, sizeof(tim));
    int trc = twai_timing_pick(bitrate_bps, &tim);
    /* Gate first (args, pins, preset, claim), driver second. */
    bool fresh = false;
    int gate = espm_hw_gate_twai_x(controller, tx_pin, rx_pin, bitrate_bps, trc, &fresh);
    if (gate != 0) return gate;
    int fin = espm_hw_init_result(ESPM_BUS_TWAI, controller, fresh,
                                  twai_bring_up(controller, tx_pin, rx_pin, bitrate_bps, &tim, !fresh));
    if (fin != 0) return fin;
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_TWAI);
    return 0;
}

static int wrap_twai_send(int controller, uint32_t id, const void *data, size_t len,
                          bool extended, bool rtr, uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_TWAI, controller);
    if (chk != 0) return chk;
    if (controller < 0 || controller >= ESPM_TWAI_CONTROLLERS) return -EPERM;
    if (timeout_ms > ESPM_HW_TIMEOUT_MAX_MS) return -EINVAL;
    if (id > (extended ? 0x1FFFFFFFu : 0x7FFu)) return -EINVAL;   /* never truncated */
    if (len > 8) return -EINVAL;
    if (!rtr && len > 0 && !data) return -EINVAL;
    twai_message_t m;
    memset(&m, 0, sizeof(m));
    m.identifier       = id;
    m.extd             = extended ? 1 : 0;
    m.rtr              = rtr ? 1 : 0;
    m.data_length_code = (uint8_t)len;
    if (!rtr && len > 0) memcpy(m.data, data, len);   /* module pointer: before the lock */

    /* A region: the task is not deleted inside the driver call, which would leave the lock taken for good. */
    if (!espm_registry_region_enter()) return -EPERM;
    if (xSemaphoreTake(s_twai_txl[controller], pdMS_TO_TICKS(ESPM_TWAI_LOCK_MS)) != pdTRUE) {
        espm_registry_region_leave();
        return -EAGAIN;
    }
    int rc;
    chk = espm_hw_io_check(ESPM_BUS_TWAI, controller);   /* possession again, lock is ours */
    if (chk != 0) {
        rc = chk;
    } else if (!s_twai[controller].up) {
        rc = -EPERM;
    } else {
        esp_err_t e = twai_transmit_v2(s_twai[controller].h, &m, pdMS_TO_TICKS(timeout_ms));
        if (e == ESP_ERR_TIMEOUT) {
            /* TX queue full for the whole delay: a calm bus ONLY if RUNNING. A node that fell
             * off the bus (bus-off) never drains its queue and lands here too (same rule as recv). */
            twai_status_info_t si;
            if (twai_get_status_info_v2(s_twai[controller].h, &si) != ESP_OK) rc = -EIO;
            else rc = (si.state == TWAI_STATE_RUNNING) ? -ETIMEDOUT : -ENETDOWN;
        } else {
            rc = (e == ESP_OK)                 ? 0
               : (e == ESP_ERR_INVALID_STATE)  ? -ENETDOWN       /* not RUNNING: bus-off / recovering / stopped */
               : (e == ESP_ERR_INVALID_ARG)    ? -EINVAL : -EIO;
        }
    }
    xSemaphoreGive(s_twai_txl[controller]);
    espm_registry_region_leave();
    return rc;
}

static int wrap_twai_recv(int controller, uint32_t *out_id, void *out_data,
                          size_t *out_len, bool *out_extended, bool *out_rtr,
                          uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_TWAI, controller);
    if (chk != 0) return chk;
    if (controller < 0 || controller >= ESPM_TWAI_CONTROLLERS) return -EPERM;
    if (!out_id || !out_data || !out_len || !out_extended || !out_rtr) return -EINVAL;
    if (timeout_ms > ESPM_HW_TIMEOUT_MAX_MS) return -EINVAL;

    if (!espm_registry_region_enter()) return -EPERM;      /* a region, see wrap_twai_send */
    if (xSemaphoreTake(s_twai_rxl[controller], pdMS_TO_TICKS(ESPM_TWAI_LOCK_MS)) != pdTRUE) {
        espm_registry_region_leave();
        return -EAGAIN;
    }
    int rc;
    twai_message_t m;
    memset(&m, 0, sizeof(m));
    chk = espm_hw_io_check(ESPM_BUS_TWAI, controller);
    if (chk != 0) {
        rc = chk;
    } else if (!s_twai[controller].up) {
        rc = -EPERM;
    } else {
        twai_handle_t h = s_twai[controller].h;
        esp_err_t e = twai_receive_v2(h, &m, pdMS_TO_TICKS(timeout_ms));
        if (e == ESP_OK) {
            rc = 0;
        } else if (e == ESP_ERR_TIMEOUT) {
            /* Nothing arrived. That is "quiet bus" ONLY if we are RUNNING. */
            twai_status_info_t si;
            if (twai_get_status_info_v2(h, &si) != ESP_OK) rc = -EIO;
            else rc = (si.state == TWAI_STATE_RUNNING) ? -ETIMEDOUT : -ENETDOWN;
        } else if (e == ESP_ERR_INVALID_STATE) {
            rc = -ENETDOWN;
        } else {
            rc = -EIO;
        }
    }
    xSemaphoreGive(s_twai_rxl[controller]);
    espm_registry_region_leave();
    if (rc == 0) {                                   /* module pointers: lock released */
        size_t n = m.data_length_code > 8 ? 8 : m.data_length_code;
        memset(out_data, 0, 8);
        if (!m.rtr) memcpy(out_data, m.data, n);
        *out_id = m.identifier; *out_len = n;
        *out_extended = m.extd ? true : false; *out_rtr = m.rtr ? true : false;
    }
    return rc;
}

static int wrap_twai_get_status(int controller, int *out_state,
                                uint32_t *out_tx_err_count, uint32_t *out_rx_err_count)
{
    int chk = espm_hw_io_check(ESPM_BUS_TWAI, controller);
    if (chk != 0) return chk;
    if (controller < 0 || controller >= ESPM_TWAI_CONTROLLERS) return -EPERM;
    if (!out_state || !out_tx_err_count || !out_rx_err_count) return -EINVAL;
    if (xSemaphoreTake(s_twai_txl[controller], pdMS_TO_TICKS(ESPM_TWAI_LOCK_MS)) != pdTRUE)
        return -EAGAIN;
    int rc = 0;
    twai_status_info_t si;
    memset(&si, 0, sizeof(si));
    chk = espm_hw_io_check(ESPM_BUS_TWAI, controller);
    if (chk != 0) rc = chk;
    else if (!s_twai[controller].up) rc = -EPERM;
    else if (twai_get_status_info_v2(s_twai[controller].h, &si) != ESP_OK) rc = -EIO;
    xSemaphoreGive(s_twai_txl[controller]);
    if (rc != 0) return rc;
    int st;
    switch (si.state) {
    case TWAI_STATE_STOPPED:    st = ESPM_TWAI_STATE_STOPPED;    break;
    case TWAI_STATE_RUNNING:    st = ESPM_TWAI_STATE_RUNNING;    break;
    case TWAI_STATE_BUS_OFF:    st = ESPM_TWAI_STATE_BUS_OFF;    break;
    case TWAI_STATE_RECOVERING: st = ESPM_TWAI_STATE_RECOVERING; break;
    default: return -EIO;
    }
    *out_state = st; *out_tx_err_count = si.tx_error_counter; *out_rx_err_count = si.rx_error_counter;
    return 0;
}

/* One step of a state machine, never blocks: BUS_OFF -> start the recovery;
 * STOPPED (where the IDF leaves the controller after a recovery) -> start it;
 * RUNNING / RECOVERING -> nothing. The module loops recover/get_status. */
static int wrap_twai_recover(int controller)
{
    int chk = espm_hw_io_check(ESPM_BUS_TWAI, controller);
    if (chk != 0) return chk;
    if (controller < 0 || controller >= ESPM_TWAI_CONTROLLERS) return -EPERM;
    if (xSemaphoreTake(s_twai_txl[controller], pdMS_TO_TICKS(ESPM_TWAI_LOCK_MS)) != pdTRUE)
        return -EAGAIN;
    int rc = 0;
    chk = espm_hw_io_check(ESPM_BUS_TWAI, controller);
    if (chk != 0) {
        rc = chk;
    } else if (!s_twai[controller].up) {
        rc = -EPERM;
    } else {
        twai_handle_t h = s_twai[controller].h;
        twai_status_info_t si;
        if (twai_get_status_info_v2(h, &si) != ESP_OK) rc = -EIO;
        else if (si.state == TWAI_STATE_BUS_OFF)
            rc = (twai_initiate_recovery_v2(h) == ESP_OK) ? 0 : -EIO;
        else if (si.state == TWAI_STATE_STOPPED)
            rc = (twai_start_v2(h) == ESP_OK) ? 0 : -EIO;
    }
    xSemaphoreGive(s_twai_txl[controller]);
    return rc;
}
/* TWAI-CORE-END */

/* ── RMT ───────────────────────────────────────────────────────────
 * Two bus types (TX /
 * RX) indexed by a LOGICAL slot, ESPM_RES_RMT on the module. rmt_transmit and
 * rmt_receive are ASYNCHRONOUS and touch their buffer after returning, so the
 * 1 KiB symbol buffer belongs to the CHANNEL (allocated at init, freed after
 * rmt_del_channel), never to the call: a per-call buffer would be a
 * use-after-free at the first timeout. rmt_tx_symbols returns 0 only when the
 * train went out IN FULL. rmt_disable / rmt_del_channel live ONLY in
 * rmt_chan_drop (reached from *_bus_teardown, i.e. from the claimer's task);
 * the single other rmt_disable is the RX timeout cancel, on the live channel
 * of the caller's own module. Unloading a module clears ESPM_RES_RMT and
 * marks its channels DIRTY, it removes no driver. */
/* RMT-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
_Static_assert(sizeof(espm_rmt_symbol_t) == 8, "espm_rmt_symbol_t ABI size is 8 bytes");

#ifndef ESPM_RMT_LOCK_MS
#define ESPM_RMT_LOCK_MS           2000u   /* bounded: never portMAX_DELAY */
#endif
#ifndef ESPM_RMT_TEARDOWN_LOCK_MS
#define ESPM_RMT_TEARDOWN_LOCK_MS  5000u
#endif
#define ESPM_RMT_DRAIN_MS          2000u
#define ESPM_RMT_BUF_SYMBOLS       ESPM_RMT_MAX_SYMBOLS
#define ESPM_RMT_MAX_TRAIN_FACTOR  1u      /* a train may last at most 1 s */

/* Filled by the RX-done callback (ISR), read by the waiting task. */
typedef struct {
    volatile uint32_t  n;
    volatile bool      last;
    StaticSemaphore_t  sbuf;
    SemaphoreHandle_t  done;
} rmt_rx_wait_t;

typedef struct {
    rmt_channel_handle_t h;
    rmt_encoder_handle_t enc;
    bool                 en;
    uint32_t            *buf;       /* channel-owned, ESPM_RMT_BUF_SYMBOLS words */
    uint32_t             res_hz;
    int                  pin;
} rmt_tx_slot_t;

typedef struct {
    rmt_channel_handle_t h;
    bool                 en;
    uint32_t            *buf;       /* channel-owned, ESPM_RMT_BUF_SYMBOLS words */
    uint32_t             res_hz, min_ns, max_ns;
    int                  pin;
    rmt_rx_wait_t        w;
} rmt_rx_slot_t;

static rmt_tx_slot_t s_rmt_tx[ESPM_RMT_TX_SLOTS];
static rmt_rx_slot_t s_rmt_rx[ESPM_RMT_RX_SLOTS];
static StaticSemaphore_t s_rmt_txl_buf[ESPM_RMT_TX_SLOTS];
static StaticSemaphore_t s_rmt_rxl_buf[ESPM_RMT_RX_SLOTS];
static SemaphoreHandle_t s_rmt_txl[ESPM_RMT_TX_SLOTS];
static SemaphoreHandle_t s_rmt_rxl[ESPM_RMT_RX_SLOTS];

static void rmt_locks_init(void)
{
    for (int i = 0; i < ESPM_RMT_TX_SLOTS; i++)
        if (!s_rmt_txl[i]) s_rmt_txl[i] = xSemaphoreCreateMutexStatic(&s_rmt_txl_buf[i]);
    for (int i = 0; i < ESPM_RMT_RX_SLOTS; i++)
        if (!s_rmt_rxl[i]) s_rmt_rxl[i] = xSemaphoreCreateMutexStatic(&s_rmt_rxl_buf[i]);
}

/* ISR: record the outcome and wake the waiter. */
static bool IRAM_ATTR rmt_rx_done_cb(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *e, void *ctx)
{
    (void)ch;
    rmt_rx_wait_t *w = (rmt_rx_wait_t *)ctx;
    BaseType_t hp = pdFALSE;
    w->n    = (uint32_t)e->num_symbols;
    w->last = e->flags.is_last ? true : false;
    xSemaphoreGiveFromISR(w->done, &hp);
    return hp == pdTRUE;
}

/* The ONLY place rmt_disable / rmt_del_channel are called besides the RX
 * timeout cancel. Shared by TX, RX and 1-Wire. *h is cleared on success. */
static int rmt_chan_drop(rmt_channel_handle_t *h, bool *en, bool is_tx)
{
    if (!*h) return 0;
    /* A train still in flight is aborted by the disable below; the drain is
     * only a courtesy, so its outcome does not matter. */
    if (is_tx && *en) (void)rmt_tx_wait_all_done(*h, (int)ESPM_RMT_DRAIN_MS);
    if (*en) {
        if (rmt_disable(*h) != ESP_OK) return -EIO;
        *en = false;
    }
    if (rmt_del_channel(*h) != ESP_OK) return -EIO;
    *h = NULL;
    return 0;
}

/* CALLER HOLDS the slot lock. Channel first, then its buffer (the driver may
 * still read the buffer until the channel is gone). */
static int rmt_tx_bus_teardown_locked(rmt_tx_slot_t *s)
{
    int rc = rmt_chan_drop(&s->h, &s->en, true);
    if (rc != 0) return rc;
    if (s->enc) { rmt_del_encoder(s->enc); s->enc = NULL; }
    if (s->buf) { heap_caps_free(s->buf); s->buf = NULL; }
    memset(s, 0, sizeof(*s));
    return 0;
}

static int rmt_rx_bus_teardown_locked(rmt_rx_slot_t *s)
{
    int rc = rmt_chan_drop(&s->h, &s->en, false);
    if (rc != 0) return rc;
    if (s->buf) { heap_caps_free(s->buf); s->buf = NULL; }
    /* The RX-done semaphore LIVES INSIDE the slot (w.sbuf): the memset below
     * destroys its control block, so the handle must not survive it. done == NULL
     * makes rmt_rx_bring_up recreate it over the zeroed buffer (which re-inits
     * it). Safe: the channel is already deleted (no callback can fire) and the
     * slot lock is held, so nobody waits on it between here and the recreate. */
    memset(s, 0, sizeof(*s));
    return 0;
}

static int rmt_tx_bus_teardown(int slot)
{
    if (slot < 0 || slot >= ESPM_RMT_TX_SLOTS) return 0;
    if (xSemaphoreTake(s_rmt_txl[slot], pdMS_TO_TICKS(ESPM_RMT_TEARDOWN_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = rmt_tx_bus_teardown_locked(&s_rmt_tx[slot]);
    xSemaphoreGive(s_rmt_txl[slot]);
    return rc;
}

static int rmt_rx_bus_teardown(int slot)
{
    if (slot < 0 || slot >= ESPM_RMT_RX_SLOTS) return 0;
    if (xSemaphoreTake(s_rmt_rxl[slot], pdMS_TO_TICKS(ESPM_RMT_TEARDOWN_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = rmt_rx_bus_teardown_locked(&s_rmt_rx[slot]);
    xSemaphoreGive(s_rmt_rxl[slot]);
    return rc;
}

static int rmt_map_new_err(esp_err_t e)
{
    return (e == ESP_ERR_NOT_FOUND)   ? -ENOSPC     /* hardware pool exhausted */
         : (e == ESP_ERR_INVALID_ARG) ? -EINVAL
         : (e == ESP_ERR_NO_MEM)      ? -ENOMEM : -EIO;
}

/* reinit: same contract as TWAI. */
static int rmt_tx_bring_up(int slot, int pin, uint32_t res_hz, bool reinit)
{
    rmt_tx_slot_t *s = &s_rmt_tx[slot];
    if (xSemaphoreTake(s_rmt_txl[slot], pdMS_TO_TICKS(ESPM_RMT_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = 0;
    if (reinit && s->h) {
        rc = (s->pin == pin && s->res_hz == res_hz) ? 0 : -EBUSY;
        xSemaphoreGive(s_rmt_txl[slot]);
        return rc;
    }
    s->buf = heap_caps_malloc(ESPM_RMT_BUF_SYMBOLS * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s->buf) { xSemaphoreGive(s_rmt_txl[slot]); return -ENOMEM; }
    rmt_tx_channel_config_t cc;
    memset(&cc, 0, sizeof(cc));
    cc.gpio_num          = (gpio_num_t)pin;
    cc.clk_src           = RMT_CLK_SRC_DEFAULT;
    cc.resolution_hz     = res_hz;
    cc.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
    cc.trans_queue_depth = 1;
    rmt_channel_handle_t nh = NULL;
    esp_err_t e = rmt_new_tx_channel(&cc, &nh);
    if (e == ESP_OK) {
        s->h = nh;
        rmt_copy_encoder_config_t ec;
        memset(&ec, 0, sizeof(ec));
        rmt_encoder_handle_t ne = NULL;
        e = rmt_new_copy_encoder(&ec, &ne);
        if (e == ESP_OK) {
            s->enc = ne;
            e = rmt_enable(s->h);
            if (e == ESP_OK) s->en = true;
        }
    }
    if (e != ESP_OK) {
        rc = rmt_map_new_err(e);
        s->res_hz = 0;
        if (rmt_tx_bus_teardown_locked(s) != 0) { /* not measured; same class as in twai_bring_up */ }
    } else {
        s->res_hz = res_hz; s->pin = pin;
    }
    xSemaphoreGive(s_rmt_txl[slot]);
    return rc;
}

static int rmt_rx_bring_up(int slot, int pin, uint32_t res_hz, uint32_t min_ns, uint32_t max_ns, bool reinit)
{
    rmt_rx_slot_t *s = &s_rmt_rx[slot];
    if (xSemaphoreTake(s_rmt_rxl[slot], pdMS_TO_TICKS(ESPM_RMT_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = 0;
    if (reinit && s->h) {
        rc = (s->pin == pin && s->res_hz == res_hz && s->min_ns == min_ns && s->max_ns == max_ns) ? 0 : -EBUSY;
        xSemaphoreGive(s_rmt_rxl[slot]);
        return rc;
    }
    s->buf = heap_caps_malloc(ESPM_RMT_BUF_SYMBOLS * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s->buf) { xSemaphoreGive(s_rmt_rxl[slot]); return -ENOMEM; }
    if (!s->w.done) s->w.done = xSemaphoreCreateBinaryStatic(&s->w.sbuf);
    rmt_rx_channel_config_t cc;
    memset(&cc, 0, sizeof(cc));
    cc.gpio_num          = (gpio_num_t)pin;
    cc.clk_src           = RMT_CLK_SRC_DEFAULT;
    cc.resolution_hz     = res_hz;
    cc.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
    rmt_channel_handle_t nh = NULL;
    esp_err_t e = rmt_new_rx_channel(&cc, &nh);
    if (e == ESP_OK) {
        s->h = nh;
        rmt_rx_event_callbacks_t cbs = { .on_recv_done = rmt_rx_done_cb };
        e = rmt_rx_register_event_callbacks(s->h, &cbs, &s->w);
        if (e == ESP_OK) {
            e = rmt_enable(s->h);
            if (e == ESP_OK) s->en = true;
        }
    }
    if (e != ESP_OK) {
        rc = rmt_map_new_err(e);
        if (rmt_rx_bus_teardown_locked(s) != 0) { /* not measured; same class as in twai_bring_up */ }
    } else {
        s->res_hz = res_hz; s->min_ns = min_ns; s->max_ns = max_ns; s->pin = pin;
    }
    xSemaphoreGive(s_rmt_rxl[slot]);
    return rc;
}

static int wrap_rmt_tx_init(int channel, int gpio_pin, uint32_t resolution_hz)
{
    bool fresh = false;
    int gate = espm_hw_gate_rmt_tx_x(channel, gpio_pin, resolution_hz, &fresh);
    if (gate != 0) return gate;
    int fin = espm_hw_init_result(ESPM_BUS_RMT_TX, channel, fresh,
                                  rmt_tx_bring_up(channel, gpio_pin, resolution_hz, !fresh));
    if (fin != 0) return fin;
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_RMT);
    return 0;
}

static int wrap_rmt_rx_init(int channel, int gpio_pin, uint32_t resolution_hz,
                            uint32_t min_ns, uint32_t max_ns)
{
    bool fresh = false;
    int gate = espm_hw_gate_rmt_rx_x(channel, gpio_pin, resolution_hz, min_ns, max_ns, &fresh);
    if (gate != 0) return gate;
    int fin = espm_hw_init_result(ESPM_BUS_RMT_RX, channel, fresh,
                                  rmt_rx_bring_up(channel, gpio_pin, resolution_hz, min_ns, max_ns, !fresh));
    if (fin != 0) return fin;
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_RMT);
    return 0;
}

static inline uint32_t rmt_word(uint32_t d0, uint32_t l0, uint32_t d1, uint32_t l1)
{ return d0 | (l0 << 15) | (d1 << 16) | (l1 << 31); }

/* Validate and pack a module train into hardware words. Reads each module
 * symbol ONCE (a concurrent writer cannot make the checked value differ from
 * the packed one). -EINVAL on anything the hardware would silently mangle:
 * a 0 duration is read as "end of train" and the rest would be dropped. */
static int rmt_train_pack(const espm_rmt_symbol_t *sym, size_t count, uint32_t *w, uint64_t *total_ticks)
{
    uint64_t total = 0;
    for (size_t i = 0; i < count; i++) {
        espm_rmt_symbol_t s = sym[i];
        if (s.level0 > 1 || s.level1 > 1) return -EINVAL;
        if (s.duration0 == 0 || s.duration0 > ESPM_RMT_TICKS_MAX || s.duration1 > ESPM_RMT_TICKS_MAX)
            return -EINVAL;
        if (s.duration1 == 0 && i != count - 1) return -EINVAL;
        total += (uint64_t)s.duration0 + s.duration1;
        w[i] = rmt_word(s.duration0, s.level0, s.duration1, s.level1);
    }
    *total_ticks = total;
    return 0;
}

static int wrap_rmt_tx_symbols(int channel, const espm_rmt_symbol_t *symbols,
                               size_t count, uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_RMT_TX, channel);
    if (chk != 0) return chk;
    if (channel < 0 || channel >= ESPM_RMT_TX_SLOTS) return -EPERM;
    if (count == 0 || count > ESPM_RMT_MAX_SYMBOLS || !symbols) return -EINVAL;
    if (timeout_ms > ESPM_HW_TIMEOUT_MAX_MS) return -EINVAL;
    uint32_t w[ESPM_RMT_MAX_SYMBOLS];
    uint64_t total = 0;
    int prc = rmt_train_pack(symbols, count, w, &total);   /* module pointer: before the lock */
    if (prc != 0) return prc;

    rmt_tx_slot_t *s = &s_rmt_tx[channel];
    if (!espm_registry_region_enter()) return -EPERM;      /* a region: no kill inside the driver wait, with the slot lock taken */
    if (xSemaphoreTake(s_rmt_txl[channel], pdMS_TO_TICKS(ESPM_RMT_LOCK_MS)) != pdTRUE) {
        espm_registry_region_leave();
        return -EAGAIN;
    }
    int rc;
    chk = espm_hw_io_check(ESPM_BUS_RMT_TX, channel);
    if (chk != 0) {
        rc = chk;
    } else if (!s->h || !s->buf) {
        rc = -EPERM;
    } else if (total > (uint64_t)s->res_hz * ESPM_RMT_MAX_TRAIN_FACTOR) {
        rc = -EINVAL;                                      /* longer than 1 s */
    } else if (rmt_tx_wait_all_done(s->h, (int)ESPM_RMT_DRAIN_MS) != ESP_OK) {
        rc = -EAGAIN;                                      /* the previous train is still out */
    } else {
        memcpy(s->buf, w, count * sizeof(uint32_t));
        rmt_transmit_config_t tc;
        memset(&tc, 0, sizeof(tc));
        esp_err_t e = rmt_transmit(s->h, s->enc, s->buf, count * sizeof(uint32_t), &tc);
        if (e != ESP_OK) {
            rc = (e == ESP_ERR_INVALID_ARG) ? -EINVAL : -EIO;
        } else {
            /* 0 = the WHOLE train went out. On timeout the train goes on:
             * the buffer is the channel's, so nothing is freed under it. */
            e = rmt_tx_wait_all_done(s->h, (int)timeout_ms);
            rc = (e == ESP_OK) ? 0 : (e == ESP_ERR_TIMEOUT) ? -ETIMEDOUT : -EIO;
        }
    }
    xSemaphoreGive(s_rmt_txl[channel]);
    espm_registry_region_leave();
    return rc;
}

/* Abort an armed receive: disable, then enable again. *en mirrors the driver
 * state: if the disable succeeded but the enable did not, the channel IS
 * disabled and *en says so (it was left true before, then every later receive
 * failed with a persistent -EIO). rmt_rx_ensure_en re-enables on next use. */
static void rmt_rx_cancel_chan(rmt_channel_handle_t h, bool *en)
{
    if (rmt_disable(h) != ESP_OK) return;            /* still enabled: *en unchanged */
    *en = false;
    if (rmt_enable(h) == ESP_OK) *en = true;
}
static int rmt_rx_ensure_en(rmt_channel_handle_t h, bool *en)
{
    if (*en) return 0;
    if (rmt_enable(h) != ESP_OK) return -EIO;
    *en = true;
    return 0;
}

/* CALLER HOLDS the slot lock. Abort an armed receive on the live channel. */
static void rmt_rx_cancel_locked(rmt_rx_slot_t *s)
{
    rmt_rx_cancel_chan(s->h, &s->en);
}

static int wrap_rmt_rx_symbols(int channel, espm_rmt_symbol_t *out_symbols,
                               size_t *inout_count, uint32_t timeout_ms)
{
    int chk = espm_hw_io_check(ESPM_BUS_RMT_RX, channel);
    if (chk != 0) return chk;
    if (channel < 0 || channel >= ESPM_RMT_RX_SLOTS) return -EPERM;
    if (!out_symbols || !inout_count) return -EINVAL;
    size_t cap = *inout_count;                              /* module pointer: before the lock */
    if (cap == 0) return -EINVAL;
    if (timeout_ms > ESPM_HW_TIMEOUT_MAX_MS) return -EINVAL;
    if (cap > ESPM_RMT_MAX_SYMBOLS) cap = ESPM_RMT_MAX_SYMBOLS;

    rmt_rx_slot_t *s = &s_rmt_rx[channel];
    uint32_t w[ESPM_RMT_MAX_SYMBOLS];
    size_t n = 0;
    bool last = true;
    if (!espm_registry_region_enter()) return -EPERM;      /* a region, see wrap_rmt_tx_symbols */
    if (xSemaphoreTake(s_rmt_rxl[channel], pdMS_TO_TICKS(ESPM_RMT_LOCK_MS)) != pdTRUE) {
        espm_registry_region_leave();
        return -EAGAIN;
    }
    int rc;
    chk = espm_hw_io_check(ESPM_BUS_RMT_RX, channel);
    if (chk != 0) {
        rc = chk;
    } else if (!s->h || !s->buf) {
        rc = -EPERM;
    } else {
        (void)xSemaphoreTake(s->w.done, 0);                 /* drop a stale completion */
        s->w.n = 0; s->w.last = false;
        int en_rc = rmt_rx_ensure_en(s->h, &s->en);         /* a failed re-enable after a cancel is retried here */
        rmt_receive_config_t rc_cfg;
        memset(&rc_cfg, 0, sizeof(rc_cfg));
        rc_cfg.signal_range_min_ns = s->min_ns;
        rc_cfg.signal_range_max_ns = s->max_ns;
        esp_err_t e = en_rc ? ESP_FAIL : rmt_receive(s->h, s->buf, ESPM_RMT_BUF_SYMBOLS * sizeof(uint32_t), &rc_cfg);
        if (e != ESP_OK) {
            rc = (e == ESP_ERR_INVALID_ARG) ? -EINVAL : -EIO;
        } else if (xSemaphoreTake(s->w.done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            rmt_rx_cancel_locked(s);                        /* buffer is the channel's: safe */
            rc = -ETIMEDOUT;
        } else {
            n = s->w.n; last = s->w.last;
            if (n > ESPM_RMT_BUF_SYMBOLS) n = ESPM_RMT_BUF_SYMBOLS;
            memcpy(w, s->buf, n * sizeof(uint32_t));
            /* A train that filled the whole buffer may have been cut short:
             * never report it as complete. */
            if (n == 0)                                  rc = -ETIMEDOUT;
            else if (!last || n >= ESPM_RMT_BUF_SYMBOLS) rc = -EOVERFLOW;
            else                                         rc = 0;
            if (n > cap) { n = cap; rc = -EOVERFLOW; }
        }
    }
    xSemaphoreGive(s_rmt_rxl[channel]);
    espm_registry_region_leave();
    if (n > 0 && (rc == 0 || rc == -EOVERFLOW)) {           /* module pointers: lock released */
        for (size_t i = 0; i < n; i++) {
            out_symbols[i].duration0 = (uint16_t)(w[i] & 0x7FFF);
            out_symbols[i].level0    = (uint8_t)((w[i] >> 15) & 1);
            out_symbols[i].duration1 = (uint16_t)((w[i] >> 16) & 0x7FFF);
            out_symbols[i].level1    = (uint8_t)((w[i] >> 31) & 1);
        }
        *inout_count = n;                                    /* copied, truncated or not */
    }
    return rc;
}
/* RMT-CORE-END */

/* ── 1-Wire ────────────────────────────────────────────────────────
 * One line = one GPIO
 * = ESPM_BUS_ONEWIRE entry + ESPM_RES_RMT; it allocates its two hardware RMT
 * channels itself (TX open-drain + loopback, RX on the same pad), so a line
 * consumes 2 hardware channels and 0 logical RMT slots. Dallas timings are
 * frozen here, at 1 us resolution, and never exported to the module.
 * Safety guards: (a) line LOW before the reset pulse -> -EIO (a short to ground
 * would read "presence"); (b) every ROM found by search_rom is CRC8-checked and
 * a bad one is never returned; (c) write/read without a presence seen by the
 * last reset -> -ENODEV, instead of a phantom 0xFF. search_rom is bounded at
 * 1000 ms. Not verified on hardware: the presence / read-slot decoding of the RX symbols
 * is written from the Dallas timings and proven only against a host model of
 * the bus, NOT against a real slave or a logic analyser. */
/* OW-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#define ESPM_OW_RES_HZ          1000000u
#define ESPM_OW_SYMS            64
#define ESPM_OW_MAX_ROMS        16
#define ESPM_OW_WAIT_MS         50u
#define ESPM_OW_SEARCH_MAX_US   1000000LL
#ifndef ESPM_OW_LOCK_MS
#define ESPM_OW_LOCK_MS         2000u
#endif
#ifndef ESPM_OW_TEARDOWN_LOCK_MS
#define ESPM_OW_TEARDOWN_LOCK_MS 5000u
#endif
/* slot timings, us */
#define OW_RESET_LOW_US   480u
#define OW_W1_LOW_US      6u
#define OW_W1_HIGH_US     64u
#define OW_W0_LOW_US      60u
#define OW_W0_HIGH_US     10u
#define OW_RD_LOW_US      6u
#define OW_RD_HIGH_US     64u
#define OW_RD_ONE_MAX_US  12u     /* low no longer than this: the slave let go = bit 1 */
#define OW_PRES_MIN_US    30u
#define OW_PRES_MAX_US    300u
/* The RMT receiver ends a capture when either level stays longer than this. It must exceed the reset low pulse (480 us) and the
 * longest presence window (about 240 us) with margin, so the whole reset is captured; the idle line after it ends the capture. */
#define OW_RX_IDLE_NS     750000u

typedef struct {
    rmt_channel_handle_t tx, rx;
    rmt_encoder_handle_t enc;
    bool                 tx_en, rx_en;
    int                  pin;
    bool                 up;
    bool                 present;              /* the LAST reset saw a presence pulse */
    uint32_t             txbuf[ESPM_OW_SYMS];
    uint32_t             rxbuf[ESPM_OW_SYMS];
    rmt_rx_wait_t        w;
} ow_line_t;

static ow_line_t s_ow[ESPM_ONEWIRE_LINES];
static StaticSemaphore_t s_ow_lock_buf[ESPM_ONEWIRE_LINES];
static SemaphoreHandle_t s_ow_lock[ESPM_ONEWIRE_LINES];

static void ow_locks_init(void)
{
    for (int i = 0; i < ESPM_ONEWIRE_LINES; i++)
        if (!s_ow_lock[i]) s_ow_lock[i] = xSemaphoreCreateMutexStatic(&s_ow_lock_buf[i]);
}

/* Dallas CRC-8 (polynomial 0x31, reflected = 0x8C). Over 7 ROM bytes it must
 * equal byte 8; over all 8 bytes it is 0. */
static uint8_t ow_crc8(const uint8_t *d, size_t n)
{
    uint8_t crc = 0;
    while (n--) {
        uint8_t in = *d++;
        for (int i = 0; i < 8; i++) {
            uint8_t mix = (uint8_t)((crc ^ in) & 1u);
            crc >>= 1;
            if (mix) crc ^= 0x8C;
            in >>= 1;
        }
    }
    return crc;
}

/* CALLER HOLDS the line lock. The ONLY 1-Wire code that removes channels
 * (through rmt_chan_drop). */
static int onewire_bus_teardown_locked(ow_line_t *L)
{
    /* Best effort: BOTH channels are attempted even if the first drop fails, so a
     * stuck TX never strands the RX hardware channel until reboot. The first
     * error is returned (the caller quarantines the line). The encoder goes only
     * with its TX channel, and the slot is not wiped while anything remains. */
    int rc_tx = rmt_chan_drop(&L->tx, &L->tx_en, true);
    int rc_rx = rmt_chan_drop(&L->rx, &L->rx_en, false);
    if (rc_tx == 0 && L->enc) { rmt_del_encoder(L->enc); L->enc = NULL; }
    if (rc_tx != 0) return rc_tx;
    if (rc_rx != 0) return rc_rx;
    /* Same as RMT-RX: w.sbuf holds the semaphore, the memset destroys it, so
     * w.done goes back to NULL and onewire_bring_up recreates it. Both channels
     * are gone and the line lock is held. */
    memset(L, 0, sizeof(*L));
    return 0;
}

static int onewire_bus_teardown(int line)
{
    if (line < 0 || line >= ESPM_ONEWIRE_LINES) return 0;
    if (xSemaphoreTake(s_ow_lock[line], pdMS_TO_TICKS(ESPM_OW_TEARDOWN_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = onewire_bus_teardown_locked(&s_ow[line]);
    xSemaphoreGive(s_ow_lock[line]);
    return rc;
}

static int onewire_bring_up(int line, int pin, bool reinit)
{
    ow_line_t *L = &s_ow[line];
    if (xSemaphoreTake(s_ow_lock[line], pdMS_TO_TICKS(ESPM_OW_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = 0;
    if (reinit && L->up) {
        rc = (L->pin == pin) ? 0 : -EBUSY;
        xSemaphoreGive(s_ow_lock[line]);
        return rc;
    }
    if (!L->w.done) L->w.done = xSemaphoreCreateBinaryStatic(&L->w.sbuf);
    /* RX first, TX second: the TX channel (open-drain + loopback) must be the
     * last one to configure the pad, or it would leave it input-only. */
    rmt_rx_channel_config_t rc_cfg;
    memset(&rc_cfg, 0, sizeof(rc_cfg));
    rc_cfg.gpio_num          = (gpio_num_t)pin;
    rc_cfg.clk_src           = RMT_CLK_SRC_DEFAULT;
    rc_cfg.resolution_hz     = ESPM_OW_RES_HZ;
    rc_cfg.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
    rmt_channel_handle_t nrx = NULL;
    esp_err_t e = rmt_new_rx_channel(&rc_cfg, &nrx);
    if (e == ESP_OK) {
        L->rx = nrx;
        rmt_rx_event_callbacks_t cbs = { .on_recv_done = rmt_rx_done_cb };
        e = rmt_rx_register_event_callbacks(L->rx, &cbs, &L->w);
        if (e == ESP_OK) { e = rmt_enable(L->rx); if (e == ESP_OK) L->rx_en = true; }
    }
    if (e == ESP_OK) {
        rmt_tx_channel_config_t tc;
        memset(&tc, 0, sizeof(tc));
        tc.gpio_num          = (gpio_num_t)pin;
        tc.clk_src           = RMT_CLK_SRC_DEFAULT;
        tc.resolution_hz     = ESPM_OW_RES_HZ;
        tc.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
        tc.trans_queue_depth = 1;
        tc.flags.io_od_mode    = 1;
        tc.flags.io_loop_back  = 1;
        rmt_channel_handle_t ntx = NULL;
        e = rmt_new_tx_channel(&tc, &ntx);
        if (e == ESP_OK) {
            L->tx = ntx;
            rmt_copy_encoder_config_t ec;
            memset(&ec, 0, sizeof(ec));
            rmt_encoder_handle_t ne = NULL;
            e = rmt_new_copy_encoder(&ec, &ne);
            if (e == ESP_OK) {
                L->enc = ne;
                e = rmt_enable(L->tx);
                if (e == ESP_OK) L->tx_en = true;
            }
        }
    }
    if (e != ESP_OK) {
        rc = rmt_map_new_err(e);                     /* NOT_FOUND: fewer than 2 channels left -> -ENOSPC */
        if (onewire_bus_teardown_locked(L) != 0) { /* not measured; same class as in twai_bring_up */ }
    } else {
        L->pin = pin; L->up = true; L->present = false;
    }
    xSemaphoreGive(s_ow_lock[line]);
    return rc;
}

static int wrap_onewire_init(int line, int gpio_pin)
{
    bool fresh = false;
    int gate = espm_hw_gate_onewire_x(line, gpio_pin, &fresh);
    if (gate != 0) return gate;
    int fin = espm_hw_init_result(ESPM_BUS_ONEWIRE, line, fresh,
                                  onewire_bring_up(line, gpio_pin, !fresh));
    if (fin != 0) return fin;
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_RMT);
    return 0;
}

/* CALLER HOLDS the line lock. Abort an armed capture on the live RX channel. */
static void ow_rx_cancel(ow_line_t *L)
{
    rmt_rx_cancel_chan(L->rx, &L->rx_en);
}

/* CALLER HOLDS the line lock. Send n words, optionally capturing the line.
 * 0 on success with *rx_n symbols in L->rxbuf, else -EIO (a bounded wait
 * expired: the slot timings are microseconds, 50 ms is a dead line). */
static int ow_exchange(ow_line_t *L, const uint32_t *words, size_t n, bool want_rx, size_t *rx_n)
{
    *rx_n = 0;
    if (want_rx) {
        (void)xSemaphoreTake(L->w.done, 0);
        L->w.n = 0; L->w.last = false;
        if (rmt_rx_ensure_en(L->rx, &L->rx_en) != 0) return -EIO;
        rmt_receive_config_t rcf;
        memset(&rcf, 0, sizeof(rcf));
        rcf.signal_range_min_ns = 1000;
        rcf.signal_range_max_ns = OW_RX_IDLE_NS;
        if (rmt_receive(L->rx, L->rxbuf, sizeof(L->rxbuf), &rcf) != ESP_OK) return -EIO;
    }
    memcpy(L->txbuf, words, n * sizeof(uint32_t));
    rmt_transmit_config_t tcf;
    memset(&tcf, 0, sizeof(tcf));
    tcf.flags.eot_level = 1;                         /* release the line when the train ends */
    if (rmt_transmit(L->tx, L->enc, L->txbuf, n * sizeof(uint32_t), &tcf) != ESP_OK) {
        if (want_rx) ow_rx_cancel(L);
        return -EIO;
    }
    if (rmt_tx_wait_all_done(L->tx, (int)ESPM_OW_WAIT_MS) != ESP_OK) {
        if (want_rx) ow_rx_cancel(L);                /* RX was armed above: never leave it armed */
        return -EIO;
    }
    if (want_rx) {
        if (xSemaphoreTake(L->w.done, pdMS_TO_TICKS(ESPM_OW_WAIT_MS)) != pdTRUE) {
            ow_rx_cancel(L);
            return -EIO;
        }
        size_t got = L->w.n;
        if (got > ESPM_OW_SYMS) got = ESPM_OW_SYMS;
        *rx_n = got;
    }
    return 0;
}

/* CALLER HOLDS the line lock. 1 presence, 0 silent line, -EIO line fault. */
static int ow_reset_locked(ow_line_t *L)
{
    L->present = false;
    if (gpio_get_level((gpio_num_t)L->pin) == 0) return -EIO;   /* (a) low before the pulse */
    uint32_t w = rmt_word(OW_RESET_LOW_US, 0, 1, 1);
    size_t n = 0;
    int rc = ow_exchange(L, &w, 1, true, &n);
    if (rc != 0) return rc;
    if (gpio_get_level((gpio_num_t)L->pin) == 0) return -EIO;   /* does not come back up */
    if (n < 1) return -EIO;
    uint32_t s0 = L->rxbuf[0];
    /* the first captured pulse must be our own reset pulse, low */
    if (((s0 >> 15) & 1) != 0 || (s0 & 0x7FFF) < OW_RESET_LOW_US - 80u) return -EIO;
    if (n >= 2) {
        uint32_t s1 = L->rxbuf[1];
        uint32_t d = s1 & 0x7FFF;
        if (((s1 >> 15) & 1) == 0 && d >= OW_PRES_MIN_US && d <= OW_PRES_MAX_US) {
            L->present = true;
            return 1;
        }
    }
    return 0;
}

/* CALLER HOLDS the line lock. Write the low nbits of v, LSB first. */
static int ow_write_bits(ow_line_t *L, uint8_t v, int nbits)
{
    uint32_t w[8];
    for (int i = 0; i < nbits; i++)
        w[i] = ((v >> i) & 1) ? rmt_word(OW_W1_LOW_US, 0, OW_W1_HIGH_US, 1)
                              : rmt_word(OW_W0_LOW_US, 0, OW_W0_HIGH_US, 1);
    size_t n;
    return ow_exchange(L, w, (size_t)nbits, false, &n);
}

/* CALLER HOLDS the line lock. Read nbits slots, LSB first, into *out. */
static int ow_read_bits(ow_line_t *L, int nbits, uint8_t *out)
{
    uint32_t w[8];
    for (int i = 0; i < nbits; i++) w[i] = rmt_word(OW_RD_LOW_US, 0, OW_RD_HIGH_US, 1);
    size_t n;
    int rc = ow_exchange(L, w, (size_t)nbits, true, &n);
    if (rc != 0) return rc;
    if (n < (size_t)nbits) return -EIO;
    uint8_t v = 0;
    for (int i = 0; i < nbits; i++) {
        uint32_t s = L->rxbuf[i];
        if (((s >> 15) & 1) != 0) return -EIO;       /* the capture lost sync */
        if ((s & 0x7FFF) <= OW_RD_ONE_MAX_US) v |= (uint8_t)(1u << i);
    }
    *out = v;
    return 0;
}

/* Releases the line lock taken by ow_enter and closes its region. */
static void ow_exit(int line)
{
    xSemaphoreGive(s_ow_lock[line]);
    espm_registry_region_leave();
}

/* Common prologue of every transfer: possession, line lock, possession again.
 * Returns 0 with the lock HELD (release it with ow_exit), else the errno with the lock not held. */
static int ow_enter(int line)
{
    int chk = espm_hw_io_check(ESPM_BUS_ONEWIRE, line);
    if (chk != 0) return chk;
    if (line < 0 || line >= ESPM_ONEWIRE_LINES) return -EPERM;
    /* A region from here to ow_exit: the task is not deleted while the line lock is taken, which would leave it taken for good. */
    if (!espm_registry_region_enter()) return -EPERM;
    if (xSemaphoreTake(s_ow_lock[line], pdMS_TO_TICKS(ESPM_OW_LOCK_MS)) != pdTRUE) {
        espm_registry_region_leave();
        return -EAGAIN;
    }
    chk = espm_hw_io_check(ESPM_BUS_ONEWIRE, line);
    if (chk == 0 && !s_ow[line].up) chk = -EPERM;
    if (chk != 0) ow_exit(line);
    return chk;
}

static int wrap_onewire_reset(int line)
{
    int e = ow_enter(line);
    if (e != 0) return e;
    int rc = ow_reset_locked(&s_ow[line]);
    ow_exit(line);
    return rc;
}

static int wrap_onewire_write_byte(int line, uint8_t byte)
{
    int e = ow_enter(line);
    if (e != 0) return e;
    int rc;
    if (!s_ow[line].present) rc = -ENODEV;           /* (c) nobody answered the last reset */
    else rc = ow_write_bits(&s_ow[line], byte, 8);
    ow_exit(line);
    return rc;
}

static int wrap_onewire_read_byte(int line)
{
    int e = ow_enter(line);
    if (e != 0) return e;
    int rc;
    uint8_t v = 0;
    if (!s_ow[line].present) rc = -ENODEV;           /* (c) never a phantom 0xFF */
    else { rc = ow_read_bits(&s_ow[line], 8, &v); if (rc == 0) rc = v; }
    ow_exit(line);
    return rc;
}

/* Standard Dallas ROM search, one ROM per pass. Returns the number of ROMs
 * (0..max_roms), -ENODEV (no presence), -EIO (line noise or a ROM whose CRC is
 * wrong: out_roms undefined), -ENOSPC (max_roms reached, more devices remain:
 * out_roms holds max_roms VALID ROMs), -ETIMEDOUT (1000 ms overall bound). */
static int wrap_onewire_search_rom(int line, uint8_t *out_roms, size_t max_roms)
{
    int e = ow_enter(line);
    if (e != 0) return e;
    if (!out_roms || max_roms == 0 || max_roms > ESPM_OW_MAX_ROMS) {
        ow_exit(line);
        return -EINVAL;
    }
    ow_line_t *L = &s_ow[line];
    uint8_t roms[ESPM_OW_MAX_ROMS][8];
    size_t found = 0;
    int rc = 0;
    int last_disc = 0;
    bool last_device = false;
    int64_t t0 = esp_timer_get_time();
    while (!last_device && rc == 0) {
        int pr = ow_reset_locked(L);
        if (pr < 0) { rc = pr; break; }
        if (pr == 0) { rc = -ENODEV; break; }
        if (ow_write_bits(L, 0xF0, 8) != 0) { rc = -EIO; break; }
        uint8_t rom[8];
        memset(rom, 0, sizeof(rom));
        int last_zero = 0;
        for (int bit = 1; bit <= 64 && rc == 0; bit++) {
            if (esp_timer_get_time() - t0 > ESPM_OW_SEARCH_MAX_US) { rc = -ETIMEDOUT; break; }
            uint8_t two = 0;
            if (ow_read_bits(L, 2, &two) != 0) { rc = -EIO; break; }
            int id = two & 1, cmp = (two >> 1) & 1;
            if (id && cmp) { rc = -EIO; break; }     /* nobody answered: the line let go */
            int dir;
            int byte_i = (bit - 1) / 8, mask = 1 << ((bit - 1) % 8);
            if (id != cmp) {
                dir = id;
            } else {
                if (bit < last_disc)        dir = (found > 0 && (roms[found - 1][byte_i] & mask)) ? 1 : 0;
                else                        dir = (bit == last_disc);
                if (!dir) last_zero = bit;
            }
            if (dir) rom[byte_i] |= (uint8_t)mask;
            if (ow_write_bits(L, (uint8_t)dir, 1) != 0) { rc = -EIO; break; }
        }
        if (rc != 0) break;
        if (ow_crc8(rom, 8) != 0) { rc = -EIO; break; }   /* (b) never return an unchecked ROM */
        memcpy(roms[found], rom, 8);
        found++;
        last_disc = last_zero;
        if (last_disc == 0) last_device = true;
        if (found == max_roms && !last_device) { rc = -ENOSPC; break; }
    }
    ow_exit(line);
    if (rc == 0 || rc == -ENOSPC) {
        memcpy(out_roms, roms, found * 8);           /* module pointer: lock released */
        if (rc == 0) rc = (int)found;
    }
    return rc;
}
/* OW-CORE-END */

/* ── DAC / PWM / PCNT ──────────────────────────────────────────────
 * Possession: ESPM_BUS_DAC
 * (channel), ESPM_BUS_PWM (LEDC channel), ESPM_BUS_PCNT (logical unit), plus
 * ESPM_RES_DAC / _PWM / _PCNT on the module. dac_oneshot_del_channel,
 * ledc_timer_pause / ledc_timer_config(deconfigure) / the gpio reset of a PWM
 * pin, and pcnt_unit_stop .. pcnt_del_unit live ONLY in the *_teardown
 * functions, reached from espm_bus_driver_delete at the claim of a DIRTY bus,
 * on the claimer's task (ledc_stop is also called, by design, by pwm_stop).
 * Unloading a module clears ESPM_RES_DAC / _PWM / _PCNT and marks the buses
 * DIRTY, it removes no driver.
 * Accepted limitation: the output of a DAC or PWM channel of a
 * dead module PERSISTS (DAC voltage frozen, PWM signal running) until the next
 * claim of that channel. There is deliberately no quiesce hook on HELD->DIRTY:
 * it would have to run in _finish_teardown (panic path). A PCNT left DIRTY just
 * keeps counting an input: harmless. Module authors: "the output of a dead
 * module persists".
 * Every lock below is taken with a BOUNDED delay (never portMAX_DELAY) and NO
 * synchronisation object lives inside a struct that is memset at teardown; the
 * PCNT overflow flags (written by the ISR callback) live in their own array,
 * outside the state struct, so the ISR context pointer stays valid.
 * Not verified on hardware: voltages, waveforms, PCNT quadrature sign, the wrap-at-limit
 * behaviour: to be measured with a PWM -> PCNT wire and a DAC -> ADC wire. */
_Static_assert(ESPM_PWM_CHANNELS == SOC_LEDC_CHANNEL_NUM, "LEDC channel table of espm_hwguard.h is wrong for this target");
_Static_assert(ESPM_PWM_RES_MAX == SOC_LEDC_TIMER_BIT_WIDTH, "LEDC resolution table of espm_hwguard.h is wrong for this target");
_Static_assert(LEDC_TIMER_0 + ESPM_PWM_TIMERS < LEDC_TIMER_MAX, "the PWM pool (timers 1..3) must exist on this target");
#if SOC_PCNT_SUPPORTED
_Static_assert(ESPM_PCNT_UNITS <= SOC_PCNT_UNITS_PER_GROUP, "logical PCNT units exceed the hardware");
#endif

/* DAC-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#ifndef ESPM_DAC_LOCK_MS
#define ESPM_DAC_LOCK_MS  2000u   /* bounded: never portMAX_DELAY */
#endif
#if SOC_DAC_SUPPORTED
static dac_oneshot_handle_t s_dac[ESPM_DAC_CHANNELS];
#endif
static StaticSemaphore_t s_dac_lock_buf;
static SemaphoreHandle_t s_dac_lock;

static void dac_locks_init(void)
{
    if (!s_dac_lock) s_dac_lock = xSemaphoreCreateMutexStatic(&s_dac_lock_buf);
}

/* Driver removal for a channel handed on (DIRTY -> claim), claiming task only.
 * Idempotent: a channel never brought up returns 0. Failure -> -EIO and the
 * handle is kept (the bus is quarantined). */
static int dac_bus_teardown(int ch)
{
#if SOC_DAC_SUPPORTED
    if (ch < 0 || ch >= ESPM_DAC_CHANNELS) return 0;
    if (xSemaphoreTake(s_dac_lock, pdMS_TO_TICKS(ESPM_DAC_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = 0;
    if (s_dac[ch]) {
        if (dac_oneshot_del_channel(s_dac[ch]) == ESP_OK) s_dac[ch] = NULL;
        else rc = -EIO;
    }
    xSemaphoreGive(s_dac_lock);
    return rc;
#else
    (void)ch;
    return 0;
#endif
}

#if SOC_DAC_SUPPORTED
/* 0, or -errno. Repeated init by the owner: nothing touched. The channel
 * output is explicitly 0 until the first dac_write. */
static int dac_bring_up(int ch)
{
    if (xSemaphoreTake(s_dac_lock, pdMS_TO_TICKS(ESPM_DAC_LOCK_MS)) != pdTRUE) return -EAGAIN;
    int rc = 0;
    if (!s_dac[ch]) {
        dac_oneshot_config_t cc = { .chan_id = (dac_channel_t)ch };
        dac_oneshot_handle_t h = NULL;
        esp_err_t e = dac_oneshot_new_channel(&cc, &h);
        if (e != ESP_OK) {
            /* INVALID_STATE: the channel is in use by firmware code. An error,
             * never a silent success. */
            rc = (e == ESP_ERR_INVALID_STATE) ? -EBUSY
               : (e == ESP_ERR_NO_MEM)        ? -ENOMEM
               : (e == ESP_ERR_INVALID_ARG)   ? -EINVAL : -EIO;
        } else if (dac_oneshot_output_voltage(h, 0) != ESP_OK) {
            dac_oneshot_del_channel(h);
            rc = -EIO;
        } else {
            s_dac[ch] = h;
        }
    }
    xSemaphoreGive(s_dac_lock);
    return rc;
}
#endif

static int wrap_dac_init(int channel)
{
    /* Gate first (capability, range, pin, claim), driver second. */
    bool fresh = false;
    int gate = espm_hw_gate_dac_x(channel, &fresh);
    if (gate != 0) return gate;
#if SOC_DAC_SUPPORTED
    int fin = espm_hw_init_result(ESPM_BUS_DAC, channel, fresh, dac_bring_up(channel));
    if (fin != 0) return fin;
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_DAC);
    return 0;
#else
    return espm_hw_init_result(ESPM_BUS_DAC, channel, fresh, -ENOTSUP);   /* unreachable: the gate said -ENOTSUP */
#endif
}

/* value is a CODE, never volts: 0..255 is the whole uint8_t space, no clamp. */
static int wrap_dac_write(int channel, uint8_t value)
{
    int chk = espm_hw_dac_check(channel);
    if (chk != 0) return chk;
#if SOC_DAC_SUPPORTED
    if (xSemaphoreTake(s_dac_lock, pdMS_TO_TICKS(ESPM_DAC_LOCK_MS)) != pdTRUE) return -EAGAIN;
    int rc;
    chk = espm_hw_io_check(ESPM_BUS_DAC, channel);   /* possession again, lock is ours */
    if (chk != 0) rc = chk;
    else if (!s_dac[channel]) rc = -EPERM;
    else rc = (dac_oneshot_output_voltage(s_dac[channel], value) == ESP_OK) ? 0 : -EIO;
    xSemaphoreGive(s_dac_lock);
    return rc;
#else
    (void)value;
    return -ENOTSUP;
#endif
}
/* DAC-CORE-END */

/* PWM-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#ifndef ESPM_PWM_LOCK_MS
#define ESPM_PWM_LOCK_MS  2000u   /* bounded: never portMAX_DELAY */
#endif
/* ONE clock source for every timer (hosts other than esp32/s2 have a single
 * shared source): never LEDC_AUTO_CLK, which may pick a source per timer. */
#if CONFIG_IDF_TARGET_ESP32C6
  #define ESPM_PWM_CLK_CFG  LEDC_USE_PLL_DIV_CLK
#else
  #define ESPM_PWM_CLK_CFG  LEDC_USE_APB_CLK
#endif
#define PWM_MODE        LEDC_LOW_SPEED_MODE
/* pool index 0..2 -> LEDC timer 1..3 (timer 0 belongs to the camera) */
#define PWM_LEDC_TIMER(i)  ((ledc_timer_t)(LEDC_TIMER_0 + 1 + (i)))

typedef struct {
    bool     cfg;        /* pwm_init succeeded: the channel holds a timer reference */
    bool     running;    /* false after pwm_stop */
    int      pin;
    uint32_t freq;
    uint8_t  res;
    int      timer;      /* pool index */
} pwm_chan_t;

typedef struct {
    uint32_t freq;
    uint8_t  res;
    int      refcount;
} pwm_timer_t;

static pwm_chan_t  s_pwm[ESPM_PWM_CHANNELS];
static pwm_timer_t s_pwmt[ESPM_PWM_TIMERS];
static StaticSemaphore_t s_pwm_lock_buf;
static SemaphoreHandle_t s_pwm_lock;

static void pwm_locks_init(void)
{
    if (!s_pwm_lock) s_pwm_lock = xSemaphoreCreateMutexStatic(&s_pwm_lock_buf);
}

/* CALLER HOLDS s_pwm_lock. Gives one reference of timer t back; at zero the
 * timer is paused THEN deconfigured (the IDF wants that order and does not
 * check that no channel still uses it: the refcount is what guarantees it). */
static int pwm_timer_teardown_locked(int t)
{
    if (t < 0 || t >= ESPM_PWM_TIMERS || s_pwmt[t].refcount <= 0) return 0;
    int rc = 0;
    if (--s_pwmt[t].refcount == 0) {
        if (ledc_timer_pause(PWM_MODE, PWM_LEDC_TIMER(t)) != ESP_OK) {
            rc = -EIO;
        } else {
            ledc_timer_config_t tc = {
                .speed_mode  = PWM_MODE,
                .timer_num   = PWM_LEDC_TIMER(t),
                .deconfigure = true,
            };
            if (ledc_timer_config(&tc) != ESP_OK) rc = -EIO;
        }
        s_pwmt[t].freq = 0;
        s_pwmt[t].res  = 0;
    }
    return rc;
}

/* CALLER HOLDS s_pwm_lock. Best effort: every step is attempted, the first
 * failure is what the caller sees (the bus is then quarantined). */
static int pwm_chan_teardown_locked(int ch)
{
    pwm_chan_t *c = &s_pwm[ch];
    if (!c->cfg) return 0;
    int rc = 0;
    if (ledc_stop(PWM_MODE, (ledc_channel_t)ch, 0) != ESP_OK) rc = -EIO;
    if (gpio_reset_pin((gpio_num_t)c->pin) != ESP_OK && rc == 0) rc = -EIO;   /* pin no longer driven by LEDC */
    int r2 = pwm_timer_teardown_locked(c->timer);
    if (r2 != 0 && rc == 0) rc = r2;
    memset(c, 0, sizeof(*c));          /* no lock or queue lives in this struct */
    return rc;
}

/* Driver removal for a channel handed on (DIRTY -> claim), claiming task only. */
static int pwm_bus_teardown(int ch)
{
    if (ch < 0 || ch >= ESPM_PWM_CHANNELS) return 0;
    if (xSemaphoreTake(s_pwm_lock, pdMS_TO_TICKS(ESPM_PWM_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = pwm_chan_teardown_locked(ch);
    xSemaphoreGive(s_pwm_lock);
    return rc;
}

/* CALLER HOLDS s_pwm_lock. (Re)binds the channel to its timer with duty 0. */
static int pwm_chan_arm_locked(int ch)
{
    pwm_chan_t *c = &s_pwm[ch];
    ledc_channel_config_t cc = {
        .gpio_num   = c->pin,
        .speed_mode = PWM_MODE,
        .channel    = (ledc_channel_t)ch,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = PWM_LEDC_TIMER(c->timer),
        .duty       = 0,
        .hpoint     = 0,
    };
    esp_err_t e = ledc_channel_config(&cc);
    if (e != ESP_OK) return (e == ESP_ERR_INVALID_ARG) ? -EINVAL : (e == ESP_ERR_NO_MEM) ? -ENOMEM : -EIO;
    c->running = true;
    return 0;
}

/* One configuration per life: identical re-init -> 0 (rearms a stopped
 * channel), different parameters -> -EBUSY. A timer is shared only between
 * channels asking the EXACT same (freq, res); a timer with a live reference is
 * never reconfigured. */
static int pwm_bring_up(int ch, int pin, uint32_t freq, uint8_t res)
{
    if (xSemaphoreTake(s_pwm_lock, pdMS_TO_TICKS(ESPM_PWM_LOCK_MS)) != pdTRUE) return -EAGAIN;
    pwm_chan_t *c = &s_pwm[ch];
    int rc = 0;
    if (c->cfg) {
        if (c->pin == pin && c->freq == freq && c->res == res) {
            if (!c->running) rc = pwm_chan_arm_locked(ch);
        } else {
            rc = -EBUSY;
        }
        xSemaphoreGive(s_pwm_lock);
        return rc;
    }
    int t = ESPM_PWM_TIMERS;                 /* == ESPM_PWM_TIMERS: none found yet */
    bool new_timer = false;
    for (int i = 0; i < ESPM_PWM_TIMERS; i++)
        if (s_pwmt[i].refcount > 0 && s_pwmt[i].freq == freq && s_pwmt[i].res == res) { t = i; break; }
    if (t >= ESPM_PWM_TIMERS) {
        for (int i = 0; i < ESPM_PWM_TIMERS; i++)
            if (s_pwmt[i].refcount == 0) { t = i; new_timer = true; break; }
    }
    if (t >= ESPM_PWM_TIMERS) { xSemaphoreGive(s_pwm_lock); return -ENOSPC; }
    if (new_timer) {
        ledc_timer_config_t tc = {
            .speed_mode      = PWM_MODE,
            .duty_resolution = (ledc_timer_bit_t)res,
            .timer_num       = PWM_LEDC_TIMER(t),
            .freq_hz         = freq,
            .clk_cfg         = ESPM_PWM_CLK_CFG,
            .deconfigure     = false,
        };
        esp_err_t e = ledc_timer_config(&tc);
        if (e != ESP_OK) {
            /* ESP_FAIL: no divider for this (freq, res) on this clock */
            rc = (e == ESP_FAIL) ? -ERANGE : (e == ESP_ERR_INVALID_ARG) ? -EINVAL : (e == ESP_ERR_NO_MEM) ? -ENOMEM : -EIO;
            xSemaphoreGive(s_pwm_lock);
            return rc;
        }
        /* The real frequency is READ, not assumed: a rounded divider that
         * turns 1 kHz into 1.07 kHz is a refusal, not a success. */
        uint32_t real = ledc_get_freq(PWM_MODE, PWM_LEDC_TIMER(t));
        uint64_t diff = real > freq ? (uint64_t)(real - freq) : (uint64_t)(freq - real);
        if (real == 0) rc = -EIO;
        else if (diff * 100u > (uint64_t)freq) rc = -ERANGE;
        if (rc != 0) {
            s_pwmt[t].refcount = 1;                 /* hand the timer back, never keep it */
            pwm_timer_teardown_locked(t);
            xSemaphoreGive(s_pwm_lock);
            return rc;
        }
        s_pwmt[t].freq = freq;
        s_pwmt[t].res  = res;
    }
    s_pwmt[t].refcount++;
    c->cfg = true; c->running = false;
    c->pin = pin; c->freq = freq; c->res = res; c->timer = t;
    rc = pwm_chan_arm_locked(ch);
    if (rc != 0) {
        pwm_timer_teardown_locked(t);
        memset(c, 0, sizeof(*c));
    }
    xSemaphoreGive(s_pwm_lock);
    return rc;
}

static int wrap_pwm_init(int channel, int pin, uint32_t freq_hz, uint8_t resolution_bits)
{
    /* Gate first (args, range, pin, claim), driver second. */
    bool fresh = false;
    int gate = espm_hw_gate_pwm_x(channel, pin, freq_hz, resolution_bits, &fresh);
    if (gate != 0) return gate;
    int fin = espm_hw_init_result(ESPM_BUS_PWM, channel, fresh,
                                  pwm_bring_up(channel, pin, freq_hz, resolution_bits));
    if (fin != 0) return fin;
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_PWM);
    return 0;
}

/* duty == 2^res is refused (the IDF accepts it, chips differ): 100 % is
 * pwm_stop(channel, 1). */
static int wrap_pwm_set_duty(int channel, uint32_t duty)
{
    int chk = espm_hw_pwm_check(channel);
    if (chk != 0) return chk;
    if (xSemaphoreTake(s_pwm_lock, pdMS_TO_TICKS(ESPM_PWM_LOCK_MS)) != pdTRUE) return -EAGAIN;
    int rc;
    chk = espm_hw_io_check(ESPM_BUS_PWM, channel);   /* possession again, lock is ours */
    if (chk != 0) {
        rc = chk;
    } else if (!s_pwm[channel].cfg) {
        rc = -EPERM;
    } else if (!s_pwm[channel].running) {
        rc = -ENODEV;                                /* stopped: pwm_init (identical) restarts it */
    } else if (duty > ((1u << s_pwm[channel].res) - 1u)) {
        rc = -ERANGE;
    } else if (ledc_set_duty(PWM_MODE, (ledc_channel_t)channel, duty) != ESP_OK ||
               ledc_update_duty(PWM_MODE, (ledc_channel_t)channel) != ESP_OK) {
        rc = -EIO;
    } else {
        rc = 0;
    }
    xSemaphoreGive(s_pwm_lock);
    return rc;
}

/* Frees neither the channel nor its timer. Idempotent: replays the idle level. */
static int wrap_pwm_stop(int channel, int idle_level)
{
    int chk = espm_hw_pwm_check(channel);
    if (chk != 0) return chk;
    if (idle_level < 0 || idle_level > 1) return -EINVAL;
    if (xSemaphoreTake(s_pwm_lock, pdMS_TO_TICKS(ESPM_PWM_LOCK_MS)) != pdTRUE) return -EAGAIN;
    int rc;
    chk = espm_hw_io_check(ESPM_BUS_PWM, channel);
    if (chk != 0) {
        rc = chk;
    } else if (!s_pwm[channel].cfg) {
        rc = -EPERM;
    } else if (ledc_stop(PWM_MODE, (ledc_channel_t)channel, (uint32_t)idle_level) != ESP_OK) {
        rc = -EIO;
    } else {
        s_pwm[channel].running = false;
        rc = 0;
    }
    xSemaphoreGive(s_pwm_lock);
    return rc;
}
/* PWM-CORE-END */

/* PCNT-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#ifndef ESPM_PCNT_LOCK_MS
#define ESPM_PCNT_LOCK_MS  2000u   /* bounded: never portMAX_DELAY */
#endif
#define ESPM_PCNT_HIGH   32767
#define ESPM_PCNT_LOW    (-32768)

static StaticSemaphore_t s_pcnt_lock_buf[ESPM_PCNT_UNITS];
static SemaphoreHandle_t s_pcnt_lock[ESPM_PCNT_UNITS];

static void pcnt_locks_init(void)
{
    for (int i = 0; i < ESPM_PCNT_UNITS; i++)
        if (!s_pcnt_lock[i]) s_pcnt_lock[i] = xSemaphoreCreateMutexStatic(&s_pcnt_lock_buf[i]);
}

#if SOC_PCNT_SUPPORTED
/* Sticky overflow flags, written by the ISR callback. A plain flag per unit:
 * no mutex, no module pointer, no FreeRTOS call. They live OUTSIDE the state
 * struct below, which is memset at teardown, so the context pointer given to
 * the driver stays valid for the life of the firmware. */
typedef struct { volatile uint8_t hi, lo; } pcnt_ovf_t;
static pcnt_ovf_t s_pcnt_ovf[ESPM_PCNT_UNITS];

typedef struct {
    pcnt_unit_handle_t    u;          /* NULL: not installed */
    pcnt_channel_handle_t ch[2];
    int                   nch;
    bool                  enabled;
    bool                  up;
    int                   pin_a, pin_b, mode;
} pcnt_state_t;
static pcnt_state_t s_pcnt[ESPM_PCNT_UNITS];

static bool IRAM_ATTR pcnt_on_reach(pcnt_unit_handle_t unit, const pcnt_watch_event_data_t *ev, void *ctx)
{
    (void)unit;
    pcnt_ovf_t *o = (pcnt_ovf_t *)ctx;
    if (ev->watch_point_value > 0) o->hi = 1; else o->lo = 1;
    return false;
}

/* CALLER HOLDS s_pcnt_lock[u]. stop -> disable -> delete channels -> delete
 * unit -> flags cleared. Best effort, first failure reported. Also the
 * rollback of a failed bring-up (the claimer's task, never the dispatcher). */
static int pcnt_teardown_locked(int u)
{
    pcnt_state_t *st = &s_pcnt[u];
    int rc = 0;
    if (st->u) {
        if (st->enabled) {
            if (pcnt_unit_stop(st->u) != ESP_OK) rc = -EIO;
            if (pcnt_unit_disable(st->u) != ESP_OK) rc = -EIO;
        }
        for (int i = 0; i < st->nch; i++)
            if (pcnt_del_channel(st->ch[i]) != ESP_OK) rc = -EIO;
        if (pcnt_del_unit(st->u) != ESP_OK) rc = -EIO;
    }
    s_pcnt_ovf[u].hi = 0; s_pcnt_ovf[u].lo = 0;
    memset(st, 0, sizeof(*st));        /* no lock or queue lives in this struct */
    return rc;
}
#endif

/* Driver removal for a unit handed on (DIRTY -> claim), claiming task only. */
static int pcnt_bus_teardown(int u)
{
#if SOC_PCNT_SUPPORTED
    if (u < 0 || u >= ESPM_PCNT_UNITS) return 0;
    if (xSemaphoreTake(s_pcnt_lock[u], pdMS_TO_TICKS(ESPM_PCNT_LOCK_MS)) != pdTRUE) return -EBUSY;
    int rc = pcnt_teardown_locked(u);
    xSemaphoreGive(s_pcnt_lock[u]);
    return rc;
#else
    (void)u;
    return 0;
#endif
}

#if SOC_PCNT_SUPPORTED
/* Sequence imposed by the IDF states: new unit, watch points, callbacks,
 * channels, enable, clear, start. Fixed configuration: limits -32768/32767, no
 * accumulation, no glitch filter. Quadrature sign: the count INCREASES when
 * phase A leads phase B. Identical re-init -> 0, different -> -EBUSY. */
static int pcnt_bring_up(int unit, int pin_a, int pin_b, int mode)
{
    if (xSemaphoreTake(s_pcnt_lock[unit], pdMS_TO_TICKS(ESPM_PCNT_LOCK_MS)) != pdTRUE) return -EAGAIN;
    pcnt_state_t *st = &s_pcnt[unit];
    int rc = 0;
    if (st->up) {
        rc = (st->pin_a == pin_a && st->pin_b == pin_b && st->mode == mode) ? 0 : -EBUSY;
        xSemaphoreGive(s_pcnt_lock[unit]);
        return rc;
    }
    pcnt_unit_config_t uc = { .low_limit = ESPM_PCNT_LOW, .high_limit = ESPM_PCNT_HIGH, .intr_priority = 0 };
    uc.flags.accum_count = 0;
    esp_err_t e = pcnt_new_unit(&uc, &st->u);
    if (e != ESP_OK) {
        st->u = NULL;
        rc = (e == ESP_ERR_NOT_FOUND)   ? -ENOSPC
           : (e == ESP_ERR_NO_MEM)      ? -ENOMEM
           : (e == ESP_ERR_INVALID_ARG) ? -EINVAL : -EIO;
        xSemaphoreGive(s_pcnt_lock[unit]);
        return rc;
    }
    s_pcnt_ovf[unit].hi = 0; s_pcnt_ovf[unit].lo = 0;
    pcnt_event_callbacks_t cbs = { .on_reach = pcnt_on_reach };
    bool ok = pcnt_unit_add_watch_point(st->u, ESPM_PCNT_HIGH) == ESP_OK &&
              pcnt_unit_add_watch_point(st->u, ESPM_PCNT_LOW) == ESP_OK &&
              pcnt_unit_register_event_callbacks(st->u, &cbs, &s_pcnt_ovf[unit]) == ESP_OK;
    if (ok) {
        pcnt_chan_config_t ca = { .edge_gpio_num = pin_a, .level_gpio_num = (mode == 1) ? pin_b : -1 };
        ok = pcnt_new_channel(st->u, &ca, &st->ch[0]) == ESP_OK;
        if (ok) {
            st->nch = 1;
            if (mode == 0) {
                ok = pcnt_channel_set_edge_action(st->ch[0], PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                  PCNT_CHANNEL_EDGE_ACTION_HOLD) == ESP_OK;
            } else {
                /* A leads B: A rises with B low (+1), A falls with B high (+1) */
                ok = pcnt_channel_set_edge_action(st->ch[0], PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                  PCNT_CHANNEL_EDGE_ACTION_DECREASE) == ESP_OK &&
                     pcnt_channel_set_level_action(st->ch[0], PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
                                                   PCNT_CHANNEL_LEVEL_ACTION_KEEP) == ESP_OK;
                if (ok) {
                    pcnt_chan_config_t cb = { .edge_gpio_num = pin_b, .level_gpio_num = pin_a };
                    ok = pcnt_new_channel(st->u, &cb, &st->ch[1]) == ESP_OK;
                    if (ok) {
                        st->nch = 2;
                        /* B rises with A high (+1), B falls with A low (+1) */
                        ok = pcnt_channel_set_edge_action(st->ch[1], PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                          PCNT_CHANNEL_EDGE_ACTION_DECREASE) == ESP_OK &&
                             pcnt_channel_set_level_action(st->ch[1], PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                           PCNT_CHANNEL_LEVEL_ACTION_INVERSE) == ESP_OK;
                    }
                }
            }
        }
    }
    if (ok) { ok = pcnt_unit_enable(st->u) == ESP_OK; if (ok) st->enabled = true; }
    ok = ok && pcnt_unit_clear_count(st->u) == ESP_OK && pcnt_unit_start(st->u) == ESP_OK;
    if (!ok) {
        pcnt_teardown_locked(unit);         /* leave nothing installed: the caller gives the claim back */
        rc = -EIO;
    } else {
        st->up = true; st->pin_a = pin_a; st->pin_b = pin_b; st->mode = mode;
    }
    xSemaphoreGive(s_pcnt_lock[unit]);
    return rc;
}
#endif

static int wrap_pcnt_init(int unit, int pin_a, int pin_b, int mode)
{
    /* Gate first (capability, args, pins, claim), driver second. */
    bool fresh = false;
    int gate = espm_hw_gate_pcnt_x(unit, pin_a, pin_b, mode, &fresh);
    if (gate != 0) return gate;
#if SOC_PCNT_SUPPORTED
    int fin = espm_hw_init_result(ESPM_BUS_PCNT, unit, fresh, pcnt_bring_up(unit, pin_a, pin_b, mode));
    if (fin != 0) return fin;
    espm_registry_resource_set(xTaskGetCurrentTaskHandle(), ESPM_RES_PCNT);
    return 0;
#else
    return espm_hw_init_result(ESPM_BUS_PCNT, unit, fresh, -ENOTSUP);   /* unreachable: the gate said -ENOTSUP */
#endif
}

/* -EOVERFLOW: the counter wrapped since the last pcnt_clear (a wrapped counter
 * reads as a small plausible number). *out_count is then the SATURATED value,
 * 32767 (high) or -32768 (low), and the flag is sticky until pcnt_clear. The
 * count is read BEFORE the flags: an event landing between the two reads can
 * only produce a conservative -EOVERFLOW, never a silently wrapped value. */
static int wrap_pcnt_get_count(int unit, int16_t *out_count)
{
    int chk = espm_hw_pcnt_check(unit);
    if (chk != 0) return chk;
#if SOC_PCNT_SUPPORTED
    if (!out_count) return -EINVAL;
    if (xSemaphoreTake(s_pcnt_lock[unit], pdMS_TO_TICKS(ESPM_PCNT_LOCK_MS)) != pdTRUE) return -EAGAIN;
    int rc;
    int16_t v = 0;
    chk = espm_hw_io_check(ESPM_BUS_PCNT, unit);     /* possession again, lock is ours */
    if (chk != 0) {
        rc = chk;
    } else if (!s_pcnt[unit].up) {
        rc = -EPERM;
    } else {
        int raw = 0;
        if (pcnt_unit_get_count(s_pcnt[unit].u, &raw) != ESP_OK) {
            rc = -EIO;
        } else if (s_pcnt_ovf[unit].hi) {
            v = ESPM_PCNT_HIGH; rc = -EOVERFLOW;
        } else if (s_pcnt_ovf[unit].lo) {
            v = (int16_t)ESPM_PCNT_LOW; rc = -EOVERFLOW;
        } else {
            v = (int16_t)raw; rc = 0;
        }
    }
    xSemaphoreGive(s_pcnt_lock[unit]);
    if (rc == 0 || rc == -EOVERFLOW) *out_count = v;     /* module pointer: lock released */
    return rc;
#else
    (void)out_count;
    return -ENOTSUP;
#endif
}

/* Flags first, counter second: an event between the two gives a conservative
 * false positive, never a lost overflow. */
static int wrap_pcnt_clear(int unit)
{
    int chk = espm_hw_pcnt_check(unit);
    if (chk != 0) return chk;
#if SOC_PCNT_SUPPORTED
    if (xSemaphoreTake(s_pcnt_lock[unit], pdMS_TO_TICKS(ESPM_PCNT_LOCK_MS)) != pdTRUE) return -EAGAIN;
    int rc;
    chk = espm_hw_io_check(ESPM_BUS_PCNT, unit);
    if (chk != 0) {
        rc = chk;
    } else if (!s_pcnt[unit].up) {
        rc = -EPERM;
    } else {
        s_pcnt_ovf[unit].hi = 0;
        s_pcnt_ovf[unit].lo = 0;
        rc = (pcnt_unit_clear_count(s_pcnt[unit].u) == ESP_OK) ? 0 : -EIO;
    }
    xSemaphoreGive(s_pcnt_lock[unit]);
    return rc;
#else
    return -ENOTSUP;
#endif
}
/* PCNT-CORE-END */

/* ── Utilities ─────────────────────────────────────── */

static uint16_t icmp_cksum(const void *buf, size_t len)
{
    const uint16_t *p = (const uint16_t *)buf;
    uint32_t sum = 0;
    while (len > 1) { sum += *p++; len -= 2; }
    if (len)          sum += *(const uint8_t *)p;
    while (sum >> 16) sum  = (sum & 0xffff) + (sum >> 16);
    return (uint16_t)~sum;
}

static int wrap_icmp_ping(uint32_t ip_host, uint32_t timeout_ms)
{
    int fd = socket(AF_INET, SOCK_RAW, IPPROTO_ICMP);
    if (fd < 0) return -1;
    (void)espm_own_add(ESPM_OWN_SOCK, fd);   /* a kill inside the select below must not leak it */

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family      = AF_INET;
    dst.sin_addr.s_addr = htonl(ip_host);

    /* Build minimal ICMP echo request */
    struct {
        uint8_t  type, code;
        uint16_t checksum, id, seq;
        uint8_t  data[8];
    } pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type     = 8;   /* ICMP_ECHO */
    pkt.id       = (uint16_t)((uintptr_t)xTaskGetCurrentTaskHandle() & 0xffff);
    pkt.seq      = 1;
    pkt.checksum = icmp_cksum(&pkt, sizeof(pkt));

    int64_t t0 = esp_timer_get_time();
    if (sendto(fd, &pkt, sizeof(pkt), 0,
               (struct sockaddr *)&dst, sizeof(dst)) < 0) {
        espm_own_drop(ESPM_OWN_SOCK, fd);
        close(fd);
        return -1;
    }

    /* Wait for ICMP reply */
    fd_set rset;
    FD_ZERO(&rset);
    FD_SET(fd, &rset);
    struct timeval tv;
    tv.tv_sec  = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

    int ret = -1;
    if (select(fd + 1, &rset, NULL, NULL, &tv) > 0) {
        uint8_t rx[64];
        struct sockaddr_in from;
        socklen_t flen = sizeof(from);
        if (recvfrom(fd, rx, sizeof(rx), 0,
                     (struct sockaddr *)&from, &flen) > 0) {
            /* rx = IP header (ihl bytes) + ICMP; type=0 means ECHO_REPLY */
            uint8_t ihl  = (rx[0] & 0x0f) * 4;
            uint8_t type = (ihl < sizeof(rx)) ? rx[ihl] : 0xff;
            if (type == 0) {
                int rtt = (int)((esp_timer_get_time() - t0) / 1000);
                ret = rtt > 0 ? rtt : 1;
            }
        }
    }
    espm_own_drop(ESPM_OWN_SOCK, fd);
    close(fd);
    return ret;
}

static int wrap_wifi_get_ap_info(uint8_t bssid_out[6], uint8_t *ssid_out,
                                  uint8_t *ch_out, int8_t *rssi_out)
{
    wifi_ap_record_t info;
    if (esp_wifi_sta_get_ap_info(&info) != ESP_OK) return -1;
    if (bssid_out) memcpy(bssid_out, info.bssid, 6);
    if (ssid_out) {
        memcpy(ssid_out, info.ssid, 32);
        ssid_out[32] = 0;
    }
    if (ch_out)    *ch_out   = info.primary;
    if (rssi_out)  *rssi_out = info.rssi;
    return 0;
}

static int wrap_task_notify_by_name(const char *task_name, uint32_t value)
{
    if (!task_name) return -1;
    TaskHandle_t h = xTaskGetHandle(task_name);
    if (!h) return -1;
    xTaskNotify(h, value, eSetValueWithOverwrite);
    return 0;
}

/* ── WiFi lifecycle ──────────────────────────────────────────── */

/* WIFILIFE-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
static int wrap_wifi_init_sta(void)
{
#ifdef CONFIG_NETWORK_WIFI
    /* Bring the radio to "initialised, STA capable, started". A step that already holds is skipped,
     * so a radio that is up is left alone; a step that fails is reported, instead of returning 0
     * with a radio that is not up (a scan would then fail with nothing pointing at this call). */
    wifi_mode_t mode = WIFI_MODE_NULL;
    esp_err_t err = esp_wifi_get_mode(&mode);
    if (err == ESP_ERR_WIFI_NOT_INIT) {
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        err = esp_wifi_init(&cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "wifi_init_sta: esp_wifi_init: %s", esp_err_to_name(err));
            return -1;
        }
        mode = WIFI_MODE_NULL;
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "wifi_init_sta: esp_wifi_get_mode: %s", esp_err_to_name(err));
        return -1;
    }
    if (mode == WIFI_MODE_NULL) {
        err = esp_wifi_set_mode(WIFI_MODE_STA);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "wifi_init_sta: esp_wifi_set_mode: %s", esp_err_to_name(err));
            return -1;
        }
    }
    /* esp_wifi_start() on a radio that is already started returns ESP_OK: ESP-IDF lists no error for it. */
    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "wifi_init_sta: esp_wifi_start: %s", esp_err_to_name(err));
        return -1;
    }
    return 0;
#else
    return -1;
#endif
}

static int wrap_wifi_deinit(void)
{
#ifdef CONFIG_NETWORK_WIFI
    wifi_mode_t mode;
    if (esp_wifi_get_mode(&mode) != ESP_OK) return 0;
    esp_wifi_stop();
    esp_wifi_deinit();
    return 0;
#else
    return -1;
#endif
}
/* WIFILIFE-CORE-END */

/* ── Cellular modem ──────────────────────────────────────────── */

#ifdef CONFIG_NETWORK_GPRS
/* Forward declarations - ESPM is standalone, cannot include comm/gprs.h */
typedef struct esp_modem_dce_t esp_modem_dce_t;
extern esp_modem_dce_t *gprs_dce_get(void);
/* No length parameter: the buffer it is given receives the answer, cut to
 * CONFIG_ESP_MODEM_C_API_STR_MAX bytes with the NUL included. Every buffer passed to it below
 * has exactly that size. */
extern int              esp_modem_at(esp_modem_dce_t *dce, const char *cmd,
                                     char *out, int timeout);
/* AT+CMGS, the wait for the '>' prompt and the text, in the driver (esp_modem 1.4.2, src/esp_modem_c_api.cpp). Returns an esp_err_t:
 * ESP_OK only for a message the network confirmed, ESP_ERR_TIMEOUT when no '>' came, ESP_FAIL on a refusal of the text. */
extern int              esp_modem_send_sms(esp_modem_dce_t *dce, const char *number,
                                           const char *message);
/* MODEMCAP-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
#ifndef CONFIG_ESP_MODEM_C_API_STR_MAX
#error "CONFIG_ESP_MODEM_C_API_STR_MAX is not defined: the modem component is not part of this build"
#endif
/* wrap_modem_at, wrap_modem_signal and wrap_modem_sms_send each keep a buffer of this size on the stack of
 * the task that calls them, which is a module's task: 4096 bytes by default. The value follows a Kconfig of
 * esp_modem (128 by default) and nothing else bounds it. 256 is the ceiling: each then holds 256 bytes of a
 * 4096-byte stack, about a sixteenth, before esp_modem_at() starts its own work, and the answers these wrappers
 * read (+CSQ, +COPS) are a few dozen bytes. A larger value needs the stack of a GPRS build measured first, then
 * this number changed in a reviewed commit. The stack the driver itself uses inside esp_modem_send_sms() is not
 * measured here. */
_Static_assert(CONFIG_ESP_MODEM_C_API_STR_MAX <= 256,
               "CONFIG_ESP_MODEM_C_API_STR_MAX is above the ceiling of 256 bytes: the modem wrappers keep it on the stack of the module's task");
/* MODEMCAP-END */
#endif

/* MODEMAT-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
/* How long each query waits for the modem. */
#define ESPM_AT_CSQ_TIMEOUT_MS   3000
#define ESPM_AT_COPS_TIMEOUT_MS  5000
/* A module's buffer never reaches esp_modem_at(): the answer is copied out of a buffer of the
 * driver's own size, cut to resp_len - 1 bytes and ended with a NUL. The answer is not the module's
 * to choose (an SMS text, an operator name), and a 32-byte buffer used to be overrun by up to 96
 * bytes of it. */
static int wrap_modem_at(const char *cmd, char *resp, size_t resp_len,
                          uint32_t timeout_ms)
{
#ifdef CONFIG_NETWORK_GPRS
    esp_modem_dce_t *dce = gprs_dce_get();
    if (!dce || !cmd || !resp || resp_len == 0) return -1;
    /* A wait longer than the ceiling is refused, never cut: the call runs inside a region, and a region has a bound (ESPM_REGION_MAX_MS in
     * espm_registry_priv.h, 300 s) that a timeout chosen by the module must not be able to outrun. Checked before anything is touched. */
    if (timeout_ms > ESPM_MODEM_TIMEOUT_MAX_MS) return -1;
    char answer[CONFIG_ESP_MODEM_C_API_STR_MAX];
    answer[0] = '\0';
    /* The driver holds its command lock for the whole exchange, and a task deleted inside it never gives it back: every later modem command,
     * the firmware's GPRS reconnection included, would wait for it. The call is a region: nothing kills the task while it waits. */
    if (!espm_registry_region_enter()) return -1;
    int err = esp_modem_at(dce, cmd, answer, (int)timeout_ms);
    espm_registry_region_leave();
    answer[sizeof(answer) - 1] = '\0';
    size_t n = strlen(answer);
    if (n > resp_len - 1) n = resp_len - 1;
    memset(resp, 0, resp_len);
    memcpy(resp, answer, n);
    return err == ESP_OK ? 0 : -1;
#else
    return -1;
#endif
}

static int wrap_modem_signal(int *rssi_out, char *oper_out)
{
#ifdef CONFIG_NETWORK_GPRS
    esp_modem_dce_t *dce = gprs_dce_get();
    if (!dce) return -1;
    char resp[CONFIG_ESP_MODEM_C_API_STR_MAX] = {0};   /* esp_modem_at() fills up to this much */
    /* Both queries are one region: up to 3 s and 5 s inside the driver, whose command lock a deleted task would never give back. */
    if (!espm_registry_region_enter()) return -1;
    if (rssi_out) {
        *rssi_out = -1;
        if (esp_modem_at(dce, "AT+CSQ", resp, ESPM_AT_CSQ_TIMEOUT_MS) == ESP_OK) {
            int csq = -1;
            sscanf(resp, "+CSQ: %d", &csq);
            if (csq >= 0 && csq <= 31)
                *rssi_out = -113 + csq * 2;
        }
    }
    if (oper_out) {
        oper_out[0] = '\0';
        if (esp_modem_at(dce, "AT+COPS?", resp, ESPM_AT_COPS_TIMEOUT_MS) == ESP_OK) {
            char *q1 = strchr(resp, '"');
            if (q1) {
                char *q2 = strchr(q1 + 1, '"');
                if (q2) {
                    size_t n = (size_t)(q2 - q1 - 1);
                    if (n > 31) n = 31;
                    strncpy(oper_out, q1 + 1, n);
                    oper_out[n] = '\0';
                }
            }
        }
    }
    espm_registry_region_leave();
    return 0;
#else
    return -1;
#endif
}
/* MODEMAT-CORE-END */

/* SMS-CORE-BEGIN (extracted verbatim by test_host/run.sh: keep self-contained) */
/* The text mode is one short exchange. The rest of the send - the destination, the wait for the '>' prompt, the text, the network's
 * answer - is esp_modem_send_sms()'s, with the times it sets itself: 5 s for the prompt and 120 s for the answer to the text (esp_modem
 * 1.4.2, send_sms). So this call can now block for up to 127 s where the one before held 14 s at most.
 * The watchdog of a module that calls it would not outlast that (it is fed only by watchdog_feed(), and mod_load gives a module 30000 ms
 * unless it is passed another timeout, components/comm/loader.c, 0 = none), and a kill in the middle of the send would delete the task
 * inside the driver, which holds the modem's command lock for the whole exchange. So the call is a region of the registry: the
 * module's watchdog is extended while it lasts and nothing deletes the task. The call is not bounded here, because it cannot be:
 * esp_modem_send_sms() takes no timeout, and esp_modem_at_raw(), the one call that does, ends a line on LF where the prompt has none
 * (send_sms passes a space as the separator, which the C API does not expose), so it would see the prompt only if the CRLF and the '>'
 * came in the same read. The constraint is written on modem_sms_send in espm_module.h. All of it is read in the sources of the registry
 * and of esp_modem 1.4.2, none of it measured on a board. */
#define ESPM_SMS_STEP_TIMEOUT_MS  2000
/* The most one SMS carries, and so the most this call accepts: 160 bytes of text (one message of the GSM 7-bit
 * alphabet) and 20 characters of destination (the destination address of an SMS holds at most 20 digits, an
 * E.164 number has at most 15 and its '+' fits in the room between the two). A longer text or destination is
 * REFUSED before the modem is addressed. Cut short instead, the destination would lose its closing quote and
 * the text its Ctrl-Z, and the modem would wait for the end of a message that never comes.
 * A byte the modem reads as part of its protocol is refused the same way: a Ctrl-Z (0x1A) in the text ends it there
 * and the rest reaches the modem as a command line, and an ESC (0x1B) cancels it. The destination is held to what a
 * telephone number is made of - an optional '+' first, then at least one digit, and nothing else - instead of being searched for the
 * bytes to refuse: a list of those had missed the backspace (0x08), which the modem reads as "erase the character before
 * it" (V.250, S5), so that seven backspaces and "+CFUN=0;" became a command line of their own. They are refused, not
 * removed: what the modem receives is what the caller wrote. The length checks come first, so the strings are known to
 * end within the limit when these read them.
 * The text goes out only after the '>' prompt of AT+CMGS, and ESPM does not decide that: esp_modem_send_sms() sends AT+CMGS, waits
 * for a '>' in the modem's answer and sends nothing more without one, so a modem that is silent, refuses (ERROR, +CMS ERROR) or
 * answers a bare OK all stop there, as an error, after the 5 s of the wait. That is the driver's contract as read in the source of
 * esp_modem 1.4.2, not something measured on a board. When the modem refuses AT+CMGS it stays in command mode, and a text sent then
 * is read as a command line: one that starts with AT is executed. The version before took the timeout of esp_modem_at() for the
 * prompt, and a modem that said nothing gives the same timeout.
 * 160 bytes is not 160 septets: in the GSM 7-bit alphabet '{' '}' '[' ']' '~' '\' '|' '^' take two, and a text of 160
 * bytes holding some of them is one the modem refuses, after it was sent the text mode and the destination. */
#define ESPM_SMS_TEXT_MAX    160
#define ESPM_SMS_NUMBER_MAX  20
static int wrap_modem_sms_send(const char *number, const char *message)
{
#ifdef CONFIG_NETWORK_GPRS
    esp_modem_dce_t *dce = gprs_dce_get();
    if (!dce || !number || !message) return -1;
    /* strnlen: a string a module forgot to end is read for at most one byte past the limit. */
    size_t number_len = strnlen(number, ESPM_SMS_NUMBER_MAX + 1);
    if (number_len == 0 || number_len > ESPM_SMS_NUMBER_MAX) return -1;
    if (strnlen(message, ESPM_SMS_TEXT_MAX + 1) > ESPM_SMS_TEXT_MAX) return -1;
    size_t digits = 0;
    for (size_t i = 0; i < number_len; i++) {
        char c = number[i];
        if (c >= '0' && c <= '9') digits++;
        else if (!(i == 0 && c == '+')) return -1;
    }
    if (digits == 0) return -1;   /* a '+' alone is no number */
    if (strpbrk(message, "\x1A\x1B") != NULL) return -1;
    char resp[CONFIG_ESP_MODEM_C_API_STR_MAX] = {0};   /* esp_modem_at() fills up to this much */
    /* One region for both exchanges (up to 127 s inside the driver, whose command lock a deleted task would never give back). It opens after
     * every refusal above, so a call that is refused is not a region. */
    if (!espm_registry_region_enter()) return -1;
    int rc = -1;
    /* Text mode first. If the modem refuses it nothing else is sent: the destination and the text
     * would reach a modem that is not in the mode they are written for. */
    if (esp_modem_at(dce, "AT+CMGF=1", resp, ESPM_SMS_STEP_TIMEOUT_MS) == ESP_OK) {
        /* The rest is the driver's: the destination, the wait for the '>' prompt (nothing more is sent without it), the text with its
         * Ctrl-Z, and the network's answer to it, which decides. Only ESP_OK is a sent message. esp_modem_at() cannot do this: it shows
         * a prompt and a modem that said nothing as the same timeout. */
        rc = esp_modem_send_sms(dce, number, message) == ESP_OK ? 0 : -1;
    }
    espm_registry_region_leave();
    return rc;
#else
    return -1;
#endif
}
/* SMS-CORE-END */

/* ── init ─────────────────────────────────────────────────── */

/* ── Unavailable-entry stubs ──────────────────────────────────────────────
 *
 * A table entry that is declared but left NULL is indistinguishable from a
 * working one at compile time: the espm.h macros are plain indirect calls, so
 * a module writes ble_connect(...), the compiler is happy, and the device
 * jumps to address 0 at runtime.
 *
 * Two families were in that state. The GATT client has never been implemented
 * at all, yet the documentation advertises it. And on any chip without BLE the
 * whole BLE family was NULLed out, so the esp32 classic shipped six live
 * null pointers reachable from a signed module.
 *
 * These stubs refuse politely instead. They keep every position in the table
 * unchanged, which matters more than it sounds: removing an entry shifts all
 * the following ones and silently breaks every already-compiled module.
 *
 * ESP_LOGW rather than silence: a module getting -1 with no explanation is a
 * debugging session nobody enjoys.
 */
#define STUB_REFUSE(what) do {                                                \
        ESP_LOGW(TAG, "syscall '%s' is not implemented on this build", what); \
        return -1;                                                            \
    } while (0)

#ifndef CONFIG_BT_NIMBLE_ENABLED
static int stub_ble_connect(const uint8_t addr[6], uint8_t addr_type,
                             uint32_t timeout_ms)
{
    (void)addr; (void)addr_type; (void)timeout_ms;
    STUB_REFUSE("ble_connect");
}

static int stub_ble_disconnect(uint16_t conn_handle)
{
    (void)conn_handle;
    STUB_REFUSE("ble_disconnect");
}

static int stub_ble_gatt_discover(uint16_t conn_handle, void *services,
                                   uint16_t *count)
{
    (void)conn_handle; (void)services;
    if (count) *count = 0;
    STUB_REFUSE("ble_gatt_discover");
}

static int stub_ble_gatt_chars(uint16_t conn_handle, uint16_t start_handle,
                                uint16_t end_handle, void *chars,
                                uint16_t *count)
{
    (void)conn_handle; (void)start_handle; (void)end_handle; (void)chars;
    if (count) *count = 0;
    STUB_REFUSE("ble_gatt_chars");
}

static int stub_ble_gatt_read(uint16_t conn_handle, uint16_t val_handle,
                               void *buf, size_t *len)
{
    (void)conn_handle; (void)val_handle; (void)buf;
    if (len) *len = 0;
    STUB_REFUSE("ble_gatt_read");
}

static int stub_ble_gatt_write(uint16_t conn_handle, uint16_t val_handle,
                                const void *data, size_t len)
{
    (void)conn_handle; (void)val_handle; (void)data; (void)len;
    STUB_REFUSE("ble_gatt_write");
}

static int stub_ble_gatt_subscribe(uint16_t conn_handle, uint16_t cccd_handle,
                                    uint8_t notify, uint8_t indicate)
{
    (void)conn_handle; (void)cccd_handle; (void)notify; (void)indicate;
    STUB_REFUSE("ble_gatt_subscribe");
}

static int stub_ble_gatt_notify_poll(uint16_t *val_handle, void *buf,
                                      size_t *len, uint32_t timeout_ms)
{
    (void)val_handle; (void)buf; (void)timeout_ms;
    if (len) *len = 0;
    STUB_REFUSE("ble_gatt_notify_poll");
}

static int stub_ble_gatt_set_timeout(uint32_t ms)
{
    (void)ms;
    STUB_REFUSE("ble_gatt_set_timeout");
}

static int stub_ble_scan(uint32_t duration_ms, void *results, uint16_t *count)
{
    (void)duration_ms; (void)results;
    if (count) *count = 0;
    STUB_REFUSE("ble_scan");
}

static int stub_ble_adv_start(const uint8_t *data, uint8_t len,
                               uint16_t itvl_ms, const uint8_t *addr)
{
    (void)data; (void)len; (void)itvl_ms; (void)addr;
    STUB_REFUSE("ble_adv_start");
}

static int stub_ble_adv_stop(void)      { STUB_REFUSE("ble_adv_stop"); }
static int stub_ble_controller_init(void) { STUB_REFUSE("ble_controller_init"); }

static void stub_ble_controller_deinit(void)
{
    ESP_LOGW(TAG, "syscall 'ble_controller_deinit' is not implemented on this build");
}

/* No BLE on this build - nothing to tear down. Keeps the registry's resource
 * auto-cleanup linkable regardless of BT config. */
void espm_ble_force_shutdown(void) { }

static int stub_ble_set_addr(const uint8_t addr[6])
{
    (void)addr;
    STUB_REFUSE("ble_set_addr");
}
#endif /* !CONFIG_BT_NIMBLE_ENABLED */

/*
 * USB raw stubs: refusals until the host firmware wires its TinyUSB engine
 * behind them.
 * Same NULL-vs-stub concern as the BLE GATT stubs above: a table entry left
 * NULL is a jump to address 0 at runtime, indistinguishable from a working
 * one at compile time. These refuse with USB_ERR_NOT_READY instead - that
 * specific code (rather than STUB_REFUSE's -1) is part of the ABI 6 contract
 * so a module can tell "not implemented on this build" apart from other
 * USB_ERR_* failures once the real engine lands.
 */
#define STUB_REFUSE_USB(what) do {                                            \
        ESP_LOGW(TAG, "syscall '%s' is not implemented on this build", what); \
        return USB_ERR_NOT_READY;                                            \
    } while (0)

static int stub_usb_raw_set_descriptors(const uint8_t *device_desc, size_t device_desc_len,
                                         const uint8_t *config_desc, size_t config_desc_len,
                                         const uint8_t **string_descs, const size_t *string_lens,
                                         uint16_t string_count)
{
    (void)device_desc; (void)device_desc_len; (void)config_desc; (void)config_desc_len;
    (void)string_descs; (void)string_lens; (void)string_count;
    STUB_REFUSE_USB("usb_raw_set_descriptors");
}

static int stub_usb_raw_declare_control(const espm_usb_setup_match_t *match,
                                         const espm_usb_control_response_t *resp)
{
    (void)match; (void)resp;
    STUB_REFUSE_USB("usb_raw_declare_control");
}

static int stub_usb_raw_declare_default(const espm_usb_control_response_t *resp)
{
    (void)resp;
    STUB_REFUSE_USB("usb_raw_declare_default");
}

static int stub_usb_raw_endpoint_write(uint8_t ep_addr, const void *data, size_t len)
{
    (void)ep_addr; (void)data; (void)len;
    STUB_REFUSE_USB("usb_raw_endpoint_write");
}

static int stub_usb_raw_endpoint_read(uint8_t ep_addr, void *buf, size_t max,
                                       uint32_t timeout_ms)
{
    (void)ep_addr; (void)buf; (void)max; (void)timeout_ms;
    STUB_REFUSE_USB("usb_raw_endpoint_read");
}

static int stub_usb_raw_poll_setup(espm_usb_setup_t *out, uint32_t timeout_ms)
{
    (void)timeout_ms;
    if (out) memset(out, 0, sizeof(*out));
    STUB_REFUSE_USB("usb_raw_poll_setup");
}

static int stub_usb_raw_mode(int enable)
{
    (void)enable;
    STUB_REFUSE_USB("usb_raw_mode");
}

static int stub_usb_raw_enum_reset(void)
{
    STUB_REFUSE_USB("usb_raw_enum_reset");
}

static int stub_usb_class_declare_malformation(uint32_t class_id,
                                                const espm_usb_malform_spec_t *spec)
{
    (void)class_id; (void)spec;
    STUB_REFUSE_USB("usb_class_declare_malformation");
}

espm_err_t espm_syscall_init(espm_sys_t *sys)
{
    if (!sys) {
        return ESPM_ERR_INVALID;
    }

    memset(sys, 0, sizeof(*sys));

    /* Basic */
    sys->printf        = wrap_printf;
    sys->malloc        = malloc;
    sys->free          = free;
    sys->get_free_heap = wrap_get_free_heap;
    sys->get_time_us   = wrap_get_time_us;
    sys->random        = wrap_random;
    sys->delay_ms      = wrap_delay_ms;
    sys->delay_us      = wrap_delay_us;
    sys->strlen        = strlen;
    sys->strcmp        = strcmp;
    sys->strncmp       = strncmp;
    sys->memcpy        = memcpy;
    sys->memset        = memset;
    sys->memcmp        = memcmp;
    sys->hex_encode    = wrap_hex_encode;
    sys->base64_encode = wrap_base64_encode;

    /* Cooperative stop */
    sys->should_exit   = wrap_should_exit;

    /* System */
    sys->reboot        = wrap_reboot;
    sys->get_chip_info = wrap_get_chip_info;

    /* Memory */
    sys->caps_malloc   = wrap_caps_malloc;
    sys->caps_free     = wrap_caps_free;
    sys->caps_get_free = wrap_caps_get_free;

    /* WiFi */
    sys->wifi_scan_start = wrap_wifi_scan_start;
    sys->wifi_scan_get   = wrap_wifi_scan_get;
    sys->wifi_connect    = wrap_wifi_connect;
    sys->wifi_disconnect = wrap_wifi_disconnect;

    /* Network */
    sys->sock_create  = wrap_sock_create;
    sys->sock_connect = wrap_sock_connect;
    sys->sock_send    = wrap_sock_send;
    sys->sock_recv    = wrap_sock_recv;
    sys->sock_close   = wrap_sock_close;
    sys->sendto       = wrap_sendto;
    sys->recvfrom     = wrap_recvfrom;
    sys->dns_resolve  = wrap_dns_resolve;

    /* Crypto */
    sys->sha256 = wrap_sha256;

    /* GPIO */
    sys->gpio_set_dir = wrap_gpio_set_dir;
    sys->gpio_set     = wrap_gpio_set;
    sys->gpio_get     = wrap_gpio_get;

    /* Task */
    sys->get_tick_count    = wrap_get_tick_count;
    sys->watchdog_feed     = wrap_watchdog_feed;
    sys->task_notify_wait  = wrap_task_notify_wait;

    /* Log */
    sys->log_write = wrap_log_write;

    /* Command registration */
    sys->cmd_register   = wrap_cmd_register;
    sys->cmd_unregister = wrap_cmd_unregister;
    sys->msg_info       = wrap_msg_info;
    sys->msg_result     = wrap_msg_result;
    sys->msg_error      = wrap_msg_error;
    sys->msg_data       = wrap_msg_data;

    /* Hardware - direct MMIO, zero ESP-IDF dep */
    sys->hw_trng          = espm_hw_trng;
    sys->hw_secure_boot   = espm_hw_secure_boot;
    sys->hw_jtag_disabled = espm_hw_jtag_disabled;
    sys->hw_mac_raw       = espm_hw_mac_raw;
    sys->hw_aes_block     = espm_hw_aes_block;
    sys->hw_sha256        = espm_hw_sha256;

    /* String helpers */
    sys->snprintf = wrap_snprintf;

    /* Task management */
    sys->task_create = wrap_task_create;
    sys->task_exit   = wrap_task_exit;

    /* Network info */
    sys->get_local_ip = wrap_get_local_ip;

    /* Socket options */
    sys->setsockopt   = wrap_setsockopt;
    sys->sock_select  = wrap_sock_select;
    sys->get_arp_mac  = wrap_get_arp_mac;

    /* sock_bind */
    sys->sock_bind = wrap_sock_bind;

    /* AP mode */
    sys->ap_start      = wrap_ap_start;
    sys->ap_stop       = wrap_ap_stop;
    sys->ap_get_clients = wrap_ap_get_clients;

    /* WiFi offensive */
    sys->wifi_80211_tx    = wrap_wifi_80211_tx;
    sys->wifi_set_channel = wrap_wifi_set_channel;
    sys->wifi_set_mac     = wrap_wifi_set_mac;

    /* BLE */
#ifdef CONFIG_BT_NIMBLE_ENABLED
    sys->ble_scan              = wrap_ble_scan;
    sys->ble_adv_start         = wrap_ble_adv_start;
    sys->ble_adv_stop          = wrap_ble_adv_stop;
    sys->ble_controller_init   = wrap_ble_controller_init;
    sys->ble_controller_deinit = wrap_ble_controller_deinit;
    sys->ble_set_addr          = wrap_ble_set_addr;
#else
    sys->ble_scan              = stub_ble_scan;
    sys->ble_adv_start         = stub_ble_adv_start;
    sys->ble_adv_stop          = stub_ble_adv_stop;
    sys->ble_controller_init   = stub_ble_controller_init;
    sys->ble_controller_deinit = stub_ble_controller_deinit;
    sys->ble_set_addr          = stub_ble_set_addr;
#endif

    /* GATT client: declared in the table and advertised in the
     * docs, implemented on NimBLE (wrap_ble_*). Left NULL they are a trap a module cannot
     * detect - the macros are plain indirect calls, so `ble_connect(...)`
     * compiled cleanly and jumped to address 0. Removing the entries is not an
     * option: every following position would shift and all prebuilt modules
     * would break. Stubs keep the layout and fail honestly instead. */
#ifdef CONFIG_BT_NIMBLE_ENABLED
    sys->ble_connect       = wrap_ble_connect;
    sys->ble_disconnect    = wrap_ble_disconnect;
    sys->ble_gatt_discover = wrap_ble_gatt_discover;
    sys->ble_gatt_chars    = wrap_ble_gatt_chars;
    sys->ble_gatt_read     = wrap_ble_gatt_read;
    sys->ble_gatt_write    = wrap_ble_gatt_write;
    sys->ble_gatt_subscribe    = wrap_ble_gatt_subscribe;
    sys->ble_gatt_notify_poll  = wrap_ble_gatt_notify_poll;
    sys->ble_gatt_set_timeout  = wrap_ble_gatt_set_timeout;
#else
    sys->ble_connect       = stub_ble_connect;
    sys->ble_disconnect    = stub_ble_disconnect;
    sys->ble_gatt_discover = stub_ble_gatt_discover;
    sys->ble_gatt_chars    = stub_ble_gatt_chars;
    sys->ble_gatt_read     = stub_ble_gatt_read;
    sys->ble_gatt_write    = stub_ble_gatt_write;
    sys->ble_gatt_subscribe    = stub_ble_gatt_subscribe;
    sys->ble_gatt_notify_poll  = stub_ble_gatt_notify_poll;
    sys->ble_gatt_set_timeout  = stub_ble_gatt_set_timeout;
#endif

    /* ARP injection */
    sys->arp_send = wrap_arp_send;

    /* TCP server */
    sys->sock_listen = wrap_sock_listen;
    sys->sock_accept = wrap_sock_accept;

    /* NAPT + promiscuous sniffer */
    sys->napt_enable    = wrap_napt_enable;
    sys->promisc_start  = wrap_promisc_start;
    sys->promisc_stop   = wrap_promisc_stop;
    sys->promisc_read   = wrap_promisc_read;

    /* Sync primitives */
    sys->mutex_create  = wrap_mutex_create;
    sys->mutex_take    = wrap_mutex_take;
    sys->mutex_give    = wrap_mutex_give;
    sys->mutex_delete  = wrap_mutex_delete;
    sys->queue_create  = wrap_queue_create;
    sys->queue_send    = wrap_queue_send;
    sys->queue_recv    = wrap_queue_recv;
    sys->queue_delete  = wrap_queue_delete;

    /* Random */
    sys->random_bytes  = wrap_random_bytes;

    /* Module-private NVS storage */
    sys->nvs_set       = wrap_nvs_set;
    sys->nvs_get       = wrap_nvs_get;
    sys->nvs_del       = wrap_nvs_del;

    /* Crypto */
    sys->hmac_sha256   = wrap_hmac_sha256;
    sys->chacha20      = wrap_chacha20;

    /* UART */
    sys->uart_init     = wrap_uart_init;
    sys->uart_write    = wrap_uart_write;
    sys->uart_read     = wrap_uart_read;

    /* I2C */
    sys->i2c_init      = wrap_i2c_init;
    sys->i2c_write     = wrap_i2c_write;
    sys->i2c_read      = wrap_i2c_read;

    /* Utilities */
    sys->icmp_ping           = wrap_icmp_ping;
    sys->wifi_get_ap_info    = wrap_wifi_get_ap_info;
    sys->task_notify_by_name = wrap_task_notify_by_name;

    /* Server-channel crypto */
    sys->crypto_encrypt = (int (*)(const void *, size_t, void *, size_t))crypto_encrypt;
    sys->crypto_decrypt = (int (*)(const void *, size_t, void *, size_t))crypto_decrypt;

    /* WiFi lifecycle + cellular modem (GPRS) */
    sys->wifi_init_sta   = wrap_wifi_init_sta;
    sys->wifi_deinit     = wrap_wifi_deinit;
    sys->modem_at        = wrap_modem_at;
    sys->modem_signal    = wrap_modem_signal;
    sys->modem_sms_send  = wrap_modem_sms_send;

    /* USB raw: refusals until the host firmware wires its USB engine over them */
    sys->usb_raw_set_descriptors        = stub_usb_raw_set_descriptors;
    sys->usb_raw_declare_control        = stub_usb_raw_declare_control;
    sys->usb_raw_declare_default        = stub_usb_raw_declare_default;
    sys->usb_raw_endpoint_write         = stub_usb_raw_endpoint_write;
    sys->usb_raw_endpoint_read          = stub_usb_raw_endpoint_read;
    sys->usb_raw_poll_setup             = stub_usb_raw_poll_setup;
    sys->usb_raw_mode                   = stub_usb_raw_mode;
    sys->usb_raw_enum_reset             = stub_usb_raw_enum_reset;
    sys->usb_class_declare_malformation = stub_usb_class_declare_malformation;

    /* Bus and signal families: every slot starts as a refusal (-ENOSYS) and the wrappers below
     * overwrite the ones this component implements. The defaults go in FIRST, or a default would
     * win silently over the real wrapper. */
    spi_locks_init();   /* per-host SPI mutexes, static storage, before any module runs */
    uart_locks_init();  /* per-port UART / I2C mutexes (role + state), same rule */
    i2c_locks_init();
    espm_syscall_defaults_install(sys);

    /* SPI master, UART write with timeout, I2C combined transfer. */
    sys->spi_init           = wrap_spi_init;
    sys->spi_transfer       = wrap_spi_transfer;
    sys->uart_write_timeout = wrap_uart_write_timeout;
    sys->i2c_xfer           = wrap_i2c_xfer;

    /* ADC. */
    adc_locks_init();
    sys->adc_init           = wrap_adc_init;
    sys->adc_read_raw       = wrap_adc_read_raw;
    sys->adc_read_mv        = wrap_adc_read_mv;

    /* TWAI / RMT / 1-Wire. Their drivers are removed by the bus teardown, at the claim of
     * a DIRTY bus, not when a module is unloaded. */
    twai_locks_init();
    rmt_locks_init();
    ow_locks_init();
    sys->twai_init          = wrap_twai_init;
    sys->twai_send          = wrap_twai_send;
    sys->twai_recv          = wrap_twai_recv;
    sys->twai_get_status    = wrap_twai_get_status;
    sys->twai_recover       = wrap_twai_recover;
    sys->rmt_tx_init        = wrap_rmt_tx_init;
    sys->rmt_tx_symbols     = wrap_rmt_tx_symbols;
    sys->rmt_rx_init        = wrap_rmt_rx_init;
    sys->rmt_rx_symbols     = wrap_rmt_rx_symbols;
    sys->onewire_init       = wrap_onewire_init;
    sys->onewire_reset      = wrap_onewire_reset;
    sys->onewire_write_byte = wrap_onewire_write_byte;
    sys->onewire_read_byte  = wrap_onewire_read_byte;
    sys->onewire_search_rom = wrap_onewire_search_rom;

    /* Slave roles and UART framing. No ESPM_RES_* bit is raised for them: the bus table carries
     * the possession, and their drivers are removed by the bus teardown. */
    sys->i2c_slave_init         = wrap_i2c_slave_init;
    sys->i2c_slave_set_response = wrap_i2c_slave_set_response;
    sys->i2c_slave_poll_write   = wrap_i2c_slave_poll_write;
    sys->spi_slave_init         = wrap_spi_slave_init;
    sys->spi_slave_arm          = wrap_spi_slave_arm;
    sys->spi_slave_poll_result  = wrap_spi_slave_poll_result;
    sys->uart_init_ex           = wrap_uart_init_ex;
    sys->uart_send_break        = wrap_uart_send_break;
    sys->uart_poll_event        = wrap_uart_poll_event;

    /* DAC / PWM / PCNT. Their drivers are removed by the bus teardown, at the claim of
     * a DIRTY bus, not when a module is unloaded. */
    dac_locks_init();
    pwm_locks_init();
    pcnt_locks_init();
    sys->dac_init           = wrap_dac_init;
    sys->dac_write          = wrap_dac_write;
    sys->pwm_init           = wrap_pwm_init;
    sys->pwm_set_duty       = wrap_pwm_set_duty;
    sys->pwm_stop           = wrap_pwm_stop;
    sys->pcnt_init          = wrap_pcnt_init;
    sys->pcnt_get_count     = wrap_pcnt_get_count;
    sys->pcnt_clear         = wrap_pcnt_clear;

    /* Tunnel seal: wired only when the firmware defines the hooks */
    if (espm_fw_tun_begin) sys->tun_begin = espm_fw_tun_begin;
    if (espm_fw_tun_seal)  sys->tun_seal  = espm_fw_tun_seal;
    if (espm_fw_tun_open)  sys->tun_open  = espm_fw_tun_open;

    /* Version */
    sys->api_version = ESPM_API_VERSION;

    ESP_LOGI(TAG, "ESPM " ESPM_VERSION " syscall table initialised");
    return ESPM_OK;
}
