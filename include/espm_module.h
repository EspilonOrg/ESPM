/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Espilon Syscall & Payload Manager
 * Module interface (the product version is ESPM_VERSION, below)
 *
 * Shared between espilon-firmware and dynamically loaded modules.
 * Modules must only call the firmware through this interface - no ESP-IDF
 * symbols, no direct hardware access outside the syscall table.
 */
#ifndef ESPM_MODULE_H
#define ESPM_MODULE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Increment on any ABI-breaking change to espm_sys_t.
 *
 * A note for module authors, learned the hard way: a 64-bit division in your
 * module emits a call to __divdi3, which the loader resolves only through a
 * weak reference. If the firmware build never linked it, your module fails to
 * load outright with "unresolved symbol" and nothing points at the division.
 * 64-bit add, subtract, compare and shift are inlined by both toolchains and
 * are safe; division is not. Divide by a 32-bit value, or scale first.
 */
/* CURRENT ABI: ESPM_API_VERSION 2, espm_sys_t holds 192 syscalls (function
 * pointers) plus one data field, `uint32_t api_version`, which is not a
 * syscall. (Counted from the struct and cross-checked with sizeof on a 64-bit
 * host: 107 pointers before api_version, then api_version, then 85 after.)
 *
 * What the counter is: the shape of espm_sys_t - the number, order, types and
 * offsets of its fields - and nothing else. It is not a release number and it
 * does not track the firmware or product version. It increments only when that
 * shape changes (field added, removed, retyped or reordered). New fields go at
 * the END of the struct, never in the middle: an insertion shifts every later
 * offset and every already-compiled module silently calls the wrong function.
 *
 * API version 2 appends the three tunnel seal syscalls (tun_begin, tun_seal,
 * tun_open) at the end; nothing before them moved. API version 1 is the first
 * public ABI of the table. The loader check
 * (espm_loader.c, `required_api > ESPM_API_VERSION`) is one-directional: it
 * refuses a module that asks for MORE than this firmware provides, and cannot
 * detect a module compiled against a different shape carrying the same number.
 * Hence the rule above: any change of shape bumps the counter in the same diff.
 * I2S and camera are not in this table yet (their config structs are not
 * frozen); adding them changes the shape and therefore bumps the counter.
 */
#define ESPM_API_VERSION 2

/* Human-facing release version (surfaced in logs and docs).
 * ESPM_API_VERSION is the syscall table's own shape counter, not a release
 * number, and is never displayed. */
#define ESPM_VERSION_MAJOR 1
#define ESPM_VERSION_MINOR 0
#define ESPM_VERSION_PATCH 0
#define ESPM_VERSION       "1.0.0"

/* The longest wait modem_at() accepts for the modem's answer, in milliseconds. A larger timeout_ms is REFUSED (-1, nothing is sent), never
 * cut: the call cannot be interrupted while it waits (see modem_at, "Calls that are not interrupted"), so the wait has a bound. */
#define ESPM_MODEM_TIMEOUT_MAX_MS 120000

/*
 * Command context - passed to every dynamic command handler.
 * Stack-allocated in the server command task; do not store a pointer to it.
 *
 * module_ctx: pointer to the module's private state (set at cmd_register).
 *             Store espm_sys_t* in your private state to call syscalls
 *             from within handlers.
 */
typedef struct {
    const char *args;        /* remainder of the line after the command name (may be "") */
    const char *request_id;  /* server request ID for response routing (may be NULL)    */
    void       *module_ctx;  /* module's own private state                          */
} espm_cmd_ctx_t;

/*
 * Dynamic command handler signature.
 * Return 0 on success, negative on error.
 */
typedef int (*espm_cmd_handler_t)(espm_cmd_ctx_t *ctx);

#define ESPM_CMD_INIT  0
#define ESPM_CMD_EXEC  1
#define ESPM_CMD_STOP  2

/*
 * WiFi scan result - filled by wifi_scan_get().
 * All fields are plain integers / byte arrays; no ESP-IDF types leak here.
 * authmode values match esp_wifi_types.h wifi_auth_mode_t:
 *   0 = OPEN, 1 = WEP, 2 = WPA_PSK, 3 = WPA2_PSK, 4 = WPA_WPA2_PSK,
 *   5 = ENTERPRISE, 6 = WPA3_PSK, 7 = WPA2_WPA3_PSK, 8 = WAPI, 9 = OWE.
 */
typedef struct {
    uint8_t  bssid[6];   /* AP MAC address                           */
    uint8_t  ssid[33];   /* SSID, null-terminated                    */
    uint8_t  channel;    /* primary channel (1-14)                   */
    int8_t   rssi;       /* signal strength in dBm                   */
    uint8_t  authmode;   /* authentication mode (see above)          */
} espm_ap_record_t;      /* 41 bytes */

/*
 * BLE scan result - filled by ble_scan().
 * mfr_id = 0xFFFF means no manufacturer-specific data in advertisement.
 * addr bytes are in the order returned by the controller (reversed from display).
 */
typedef struct {
    uint8_t  addr[6];      /* device address                            */
    uint8_t  addr_type;    /* 0 = public, 1 = random                    */
    int8_t   rssi;         /* signal strength in dBm                    */
    uint16_t mfr_id;       /* company ID (0xFFFF = absent)              */
    uint8_t  mfr_data[8];  /* first 8 bytes of manufacturer data        */
    uint8_t  mfr_len;      /* total manufacturer data length            */
    uint8_t  name[32];     /* parsed local name, null-terminated        */
    uint8_t  _pad;         /* align to 4 bytes                          */
} espm_ble_device_t;       /* 52 bytes */

/*
 * BLE GATT service - filled by ble_gatt_discover().
 * uuid_len == 2 → 16-bit UUID in uuid[0..1] (little-endian)
 * uuid_len == 16 → 128-bit UUID in uuid[0..15] (little-endian)
 */
typedef struct {
    uint16_t start_handle;
    uint16_t end_handle;
    uint8_t  uuid[16];
    uint8_t  uuid_len;
    uint8_t  _pad[3];
} espm_ble_service_t;      /* 24 bytes */

/*
 * BLE GATT characteristic - filled by ble_gatt_chars().
 * properties: BLE standard properties bitmask (read=0x02, write=0x08, notify=0x10, …)
 */
typedef struct {
    uint16_t def_handle;   /* characteristic declaration handle */
    uint16_t val_handle;   /* characteristic value handle       */
    uint8_t  properties;
    uint8_t  uuid[16];
    uint8_t  uuid_len;
    uint8_t  _pad[2];
} espm_ble_char_t;         /* 24 bytes */

/*
 * BLE address types
 */
#define ESPM_BLE_ADDR_PUBLIC   0
#define ESPM_BLE_ADDR_RANDOM   1

/*
 * Connected STA record - filled by ap_get_clients().
 * ip is host byte order (0 if the client has not yet obtained a DHCP lease).
 */
typedef struct {
    uint8_t  mac[6];  /* client MAC address    */
    uint32_t ip;      /* host byte order IPv4  */
} espm_sta_record_t;  /* 10 bytes */

/*
 * USB device. Only on ESP32-S3 (native USB-OTG, GPIO19/20). usb_dev_config()
 * returns USB_ERR_NO_HARDWARE on chips without USB-OTG (ESP32, C3, C6).
 * One module owns the USB device at a time (single-owner, atomic on the
 * ownership flag only: the rest of usb_dev_config is not covered by it).
 */

/* Error codes, normalised across the 29 USB syscalls below. */
#define USB_OK                  0
#define USB_ERR_ALREADY        -1  /* usb_dev_config() called while already owned */
#define USB_ERR_NOT_CONFIGURED -2  /* class call before usb_dev_config()/usb_dev_start() */
#define USB_ERR_PARAM          -3
#define USB_ERR_NOMEM          -4
#define USB_ERR_NO_HARDWARE    -5  /* chip has no USB-OTG (ESP32, C3, C6)     */
#define USB_ERR_NOT_READY      -6
#define USB_ERR_TIMEOUT        -7
#define USB_ERR_BUSY           -8  /* momentarily unavailable: the call did nothing, try again later */

/* usb_dev_config() class bitmask - OR together the classes this device will
 * expose. Each class still needs its own usb_*_add() call once the device is
 * configured; the bitmask tells the firmware what to build the composite
 * descriptor set out of before enumeration starts. */
#define USB_CLASS_HID  0x01
#define USB_CLASS_MSC  0x02
#define USB_CLASS_CDC  0x04
#define USB_CLASS_NET  0x08

/* RMT: one symbol, durations in TICKS (resolution is fixed at rmt_*_init).
 * Defined here, independent of <hal/rmt_types.h>, to keep this header free of
 * ESP-IDF includes. The layout is 8 bytes (padding after each level) and is
 * part of the ABI. */
typedef struct {
    uint16_t duration0;   /* ticks, 0-32767 */
    uint8_t  level0;      /* 0 or 1 */
    uint16_t duration1;   /* ticks, 0-32767; 0 = end of train if last */
    uint8_t  level1;      /* 0 or 1 */
} espm_rmt_symbol_t;

#define ESPM_RMT_MAX_SYMBOLS 256   /* per-call ceiling */

/* twai_get_status() out_state values. Frozen here to the values of the ESP-IDF
 * twai_state_t enum (checked by _Static_assert in the firmware). */
#define ESPM_TWAI_STATE_STOPPED     0
#define ESPM_TWAI_STATE_RUNNING     1
#define ESPM_TWAI_STATE_BUS_OFF     2
#define ESPM_TWAI_STATE_RECOVERING  3

/* uart_poll_event() evt_type values (0 is never delivered), and the
 * fixed sizes the slave calls are specified against. Macros only: no slot, no
 * ESPM_API_VERSION bump (same as ESPM_TWAI_STATE_* above).
 * Events are COALESCED STICKY BITS, not a counter: two PARITY_ERR before the
 * module looks are ONE event. ESPM_UART_EVT_OVERFLOW covers BOTH the hardware
 * FIFO overflow and a full RX ring. Faults are never lost as long as the module
 * calls uart_read() or uart_poll_event() at least once per 32 received chunks
 * (the driver event queue depth); a module that does neither can lose faults
 * without any signal. */
#define ESPM_UART_EVT_NONE        0
#define ESPM_UART_EVT_BREAK       1
#define ESPM_UART_EVT_PARITY_ERR  2
#define ESPM_UART_EVT_FRAME_ERR   3
#define ESPM_UART_EVT_OVERFLOW    4
#define ESPM_UART_BREAK_DATA_MAX  256   /* uart_send_break(): max len */
#define ESPM_I2C_SLAVE_BUF        256   /* i2c_slave_*: RX ring and TX ring, bytes (not configurable) */

/*
 * usb_dev_config() device identity. Strings are UTF-8/ASCII, NUL-terminated,
 * owned by the module for the life of the device (firmware does not copy
 * them) - keep them static/const, never stack-allocated.
 */
typedef struct {
    uint16_t    vendor_id;
    uint16_t    product_id;
    const char *manufacturer;  /* NULL = firmware default */
    const char *product;       /* NULL = firmware default */
    const char *serial;        /* NULL = firmware default */
} espm_usb_desc_t;

/*
 * usb_dev_poll_event() event types. `data` carries the event-specific
 * payload (e.g. HID report id for USB_EVT_HID_REPORT_SENT); extend meaning
 * through `data`, never by growing the struct - its 8-byte layout is pinned
 * by the contract forever.
 */
#define USB_EVT_NONE            0  /* poll timed out - no event this cycle   */
#define USB_EVT_MOUNTED         1
#define USB_EVT_UNMOUNTED       2
#define USB_EVT_SUSPEND         3
#define USB_EVT_RESUME          4
#define USB_EVT_HID_REPORT_SENT 5  /* data = report_id                      */

typedef struct {
    uint8_t  type;     /* USB_EVT_* */
    uint8_t  _pad[3];  /* reserved, zeroed by firmware */
    uint32_t data;     /* event-specific payload */
} espm_usb_evt_t;      /* 8 bytes - pinned by contract, never resized */

/*
 * usb_hid_add() report descriptor. Firmware copies `bytes` verbatim into the
 * HID report descriptor slot - it is not validated. A malformed descriptor
 * fails enumeration silently (usb_hid_add returns 0); HID spec compliance is
 * entirely the module's responsibility.
 */
typedef struct {
    const uint8_t *bytes;
    uint16_t       len;
} espm_usb_hid_report_desc_t;


/*
 * USB raw. The interface is fully declarative: every type below is DATA the
 * module hands to the firmware; none of them carry a function pointer, and
 * none of them are ever invoked as a callback from the TinyUSB task.
 */

/* usb_raw_declare_control() / usb_raw_declare_default() action codes - what
 * the firmware does when a declared response is applied. Pure data: the
 * firmware reads this field, it never calls back into module code because
 * of it. */
#define USB_RAW_RESPOND 0  /* send espm_usb_control_response_t.response */
#define USB_RAW_STALL   1  /* STALL the control transfer                */
#define USB_RAW_NAK     2  /* NAK it (host retries)                     */

/*
 * usb_raw_declare_control() match key - the exact SETUP tuple this
 * declaration answers. All four fields must match the incoming SETUP packet
 * bit-for-bit; there is no wildcard matching in the USB raw layer. Only
 * VENDOR-type requests (bits 6..5 of bmRequestType = 0b10) are ever matched.
 */
typedef struct {
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
} espm_usb_setup_match_t;

/*
 * usb_raw_declare_control() / usb_raw_declare_default() response - pure data,
 * applied by the firmware inside the TinyUSB task without ever calling back
 * into module code. `response` is copied by the firmware at declare time
 * (see usb_raw_declare_control / usb_raw_declare_default below) - it does
 * not need to stay valid after the call returns. response_len is truncated
 * to the host's wLength by the firmware if it is longer; ignored when
 * action != USB_RAW_RESPOND.
 */
typedef struct {
    int            action;        /* USB_RAW_RESPOND / USB_RAW_STALL / USB_RAW_NAK */
    const uint8_t *response;      /* bytes to send when action == USB_RAW_RESPOND  */
    size_t         response_len;  /* 0..wLength; firmware truncates if longer      */
} espm_usb_control_response_t;

/*
 * usb_raw_poll_setup() output - the next incoming SETUP packet, reported to
 * the calling module's OWN task, never the TinyUSB task. Distinct from
 * usb_dev_poll_event()/espm_usb_evt_t: that one reports device-level
 * events (mount/suspend/...); this one reports raw SETUP packets so a
 * RAW-mode module can observe -> re-declare in a loop.
 */
typedef struct {
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} espm_usb_setup_t;

/* usb_class_declare_malformation() flags - combine with OR. Applied once by
 * the firmware to the next class response for the declared class_id, then
 * cleared - re-declare for the next mutated response. */
#define USB_MALFORM_TRUNCATE_NEXT    0x01  /* shorten the response         */
#define USB_MALFORM_CORRUPT_CHECKSUM 0x02  /* invalidate its checksum/CRC  */
#define USB_MALFORM_FLIP_BYTE        0x04  /* overwrite one byte           */

/*
 * usb_class_declare_malformation() mutation spec - pure data, applied by the
 * firmware inside the TinyUSB task to the next class response for class_id.
 * No module code runs during application.
 */
typedef struct {
    uint16_t flags;              /* USB_MALFORM_* bitmask, OR'd                      */
    uint16_t truncate_to_bytes;  /* new length, valid when TRUNCATE_NEXT is set      */
    uint8_t  corrupt_offset;     /* byte offset, valid when FLIP_BYTE or
                                     CORRUPT_CHECKSUM is set                         */
    uint8_t  corrupt_value;      /* value written at corrupt_offset when FLIP_BYTE
                                     is set (ignored for CORRUPT_CHECKSUM, which
                                     computes its own invalid value)                 */
} espm_usb_malform_spec_t;

typedef struct {
    uint8_t  mounted;             /* 1 = device enumerated and connected; 0 = disconnected */
    uint32_t ticks_since_mount;   /* FreeRTOS ticks since last mount (if mounted=1) */
    uint32_t ticks_since_unmount; /* FreeRTOS ticks since transition to disconnected (if mounted=0) */
    uint8_t  transitions;         /* Count of mount→unmount cycles observed */
} espm_usb_liveness_t;            /* 12 bytes - never resized */

/*
 * Where a syscall may be called from: a task. A module's own task, a task it made
 * with task_create() and a command handler (it runs on a task of the host
 * firmware) are tasks. A module calls no syscall from an interrupt service
 * routine (ISR) or any other interrupt context. Several syscalls take FreeRTOS
 * locks or wait, which FreeRTOS does not allow there, and the code carries no
 * guard for this case: a call made from an ISR is not refused, and what it does
 * is undefined.
 */
typedef struct {
    /* ── Basic ──────────────────────────────────────────── */
    int       (*printf)(const char *fmt, ...);
    void     *(*malloc)(size_t size);
    void      (*free)(void *ptr);
    uint32_t  (*get_free_heap)(void);
    int64_t   (*get_time_us)(void);
    uint32_t  (*random)(void);
    void      (*delay_ms)(uint32_t ms);

    /* ── System ────────────────────────────────────────── */
    void      (*reboot)(void);
    int       (*get_chip_info)(uint32_t *model, uint32_t *cores, uint32_t *rev);

    /* ── Memory ────────────────────────────────────────── */
    void     *(*caps_malloc)(size_t size, uint32_t caps);
    void      (*caps_free)(void *ptr);
    size_t    (*caps_get_free)(uint32_t caps);

    /* ── WiFi ──────────────────────────────────────────── */
    /*
     * wifi_scan_start: trigger an active 802.11 scan (all channels, blocking).
     * Returns 0 on success, -1 on failure (WiFi not initialised / busy).
     * Blocks the calling task for ~3-5 s while the radio sweeps channels.
     */
    int       (*wifi_scan_start)(void);
    /*
     * wifi_scan_get: retrieve results after a completed scan.
     *   results - pointer to a caller-allocated espm_ap_record_t[] array
     *   count   - in: capacity of the array; out: number of APs written
     * Returns 0 on success, -1 on error.
     */
    int       (*wifi_scan_get)(void *results, uint16_t *count);
    int       (*wifi_connect)(const char *ssid, const char *pass);
    int       (*wifi_disconnect)(void);

    /* ── Network (BSD sockets) ─────────────────────────── */
    int       (*sock_create)(int domain, int type, int proto);
    int       (*sock_connect)(int fd, const void *addr, uint32_t len);
    int       (*sock_send)(int fd, const void *buf, size_t len, int flags);
    int       (*sock_recv)(int fd, void *buf, size_t len, int flags);
    int       (*sock_close)(int fd);
    int       (*sendto)(int fd, const void *buf, size_t len, int flags,
                        const void *addr, uint32_t addrlen);
    int       (*recvfrom)(int fd, void *buf, size_t len, int flags,
                          void *addr, uint32_t *addrlen);

    /* ── DNS ──────────────────────────────────────────── */
    /*
     * dns_resolve: resolve hostname → IPv4 (host byte order).
     * Returns 0 on success, -1 on failure (no host / no DNS).
     * Blocking - may take up to ~5s on cold cache.
     */
    int       (*dns_resolve)(const char *hostname, uint32_t *ip_out);

    /* ── Crypto ────────────────────────────────────────── */
    int       (*sha256)(const void *in, size_t len, void *out);

    /* ── GPIO ──────────────────────────────────────────── */
    int       (*gpio_set_dir)(int pin, int mode);
    int       (*gpio_set)(int pin, int level);
    int       (*gpio_get)(int pin);

    /* ── Task/Timer ────────────────────────────────────── */
    uint32_t  (*get_tick_count)(void);
    void      (*watchdog_feed)(void);
    /* task_notify_wait: block up to timeout_ms for a notification (UINT32_MAX = no limit).
     * Returns the notification count taken (0 = the timeout expired, keep running). A non-zero
     * value is NOT proof of a stop: any notification wakes it. After a non-zero return, ask
     * should_exit() whether the module is being stopped.
     * Daemon EXEC loops must use this instead of delay_ms to exit cleanly on mod_stop. */
    int       (*task_notify_wait)(uint32_t timeout_ms);

    /* ── Log ───────────────────────────────────────────── */
    void      (*log_write)(int level, const char *tag, const char *fmt, ...);

    /* ── Hardware (direct MMIO - zero ESP-IDF dep) ─────── */
    uint32_t  (*hw_trng)(void);
    bool      (*hw_secure_boot)(void);
    bool      (*hw_jtag_disabled)(void);
    uint64_t  (*hw_mac_raw)(void);
    void      (*hw_aes_block)(const uint8_t *key, const uint8_t *in, uint8_t *out);
    void      (*hw_sha256)(const uint8_t *data, size_t len, uint8_t *out);

    /* ── Command registration ────────────────────── */
    /*
     * cmd_register: publish a named server command from INIT.
     *   name       - command string (e.g. "fakeap_start"), max 31 chars
     *   handler    - function called when the server sends that command
     *   module_ctx - opaque pointer forwarded to handler via ctx->module_ctx
     * Returns 0 on success, -1 if registry full or name collision.
     */
    int  (*cmd_register)(const char *name, espm_cmd_handler_t handler,
                         void *module_ctx);

    /*
     * cmd_unregister: remove a previously registered command.
     * Normally not needed - mod_stop removes all module commands automatically.
     */
    void (*cmd_unregister)(const char *name);

    /* Server response helpers - use request_id from espm_cmd_ctx_t */
    bool (*msg_info)  (const char *tag, const char *msg, const char *request_id);
    bool (*msg_result)(const char *tag, const char *msg, const char *request_id);
    bool (*msg_error) (const char *tag, const char *msg, const char *request_id);
    bool (*msg_data) (const char *tag, const void *data, size_t len,
                      bool eof, const char *request_id);

    /* ── String helpers ─────────────────────────────── */
    int  (*snprintf)(char *str, size_t size, const char *fmt, ...);

    /* ── Task management ─────────────────────────────── */
    /*
     * task_create: spawn a FreeRTOS task from a command handler.
     *   fn          - task body (MUST call sys->task_exit() before returning)
     *   name        - task name for debugging
     *   stack_bytes - stack depth in BYTES on every arch (xTaskCreate unit,
     *                 StackType_t = uint8_t): 8192 = 8 KB, hard max 8192.
     *                 NOT 4-byte words; 1536 is too small on Xtensa (S3 crash)
     *   arg         - passed to fn; typically malloc'd, freed by fn
     *   priority    - FreeRTOS priority. LOWERED, not refused, to the ceiling of the board
     *                 (CONFIG_ESPM_MODULE_TASK_PRIO_MAX, 4 unless the integrator changed it): a
     *                 request for 6 runs at 4, a request for 2 runs at 2. A negative value is
     *                 refused. The ceiling exists so that the integrator keeps its control tasks
     *                 (the communication task, the command worker) ABOVE every task a module can
     *                 create: a module that loops or floods the link then cannot starve the
     *                 channel that stops it. The module's own main task is held to the same
     *                 ceiling (espm_load_config_t.priority is lowered to it when it is loaded).
     * Returns 0 on success, -1 on failure. A failure creates nothing: -1 also
     * means the task was refused because the registry could not follow it, which
     * happens when the caller belongs to no loaded module, when its module is
     * being stopped, and when 16 child tasks are already alive. That limit is
     * shared by every loaded module, not granted to each. A child gives its
     * place back when it calls task_exit(), so a module that spawns tasks
     * repeatedly must check this return value.
     *
     * task_exit: call at end of every task spawned via task_create.
     *   Internally calls vTaskDelete(NULL). Mandatory - tasks must not return.
     *   Only a task made by task_create may call it: from any other task (the main task,
     *   a command handler) the call is refused and returns.
     */
    int  (*task_create)(void (*fn)(void *), const char *name,
                        uint32_t stack_bytes, void *arg, int priority);
    void (*task_exit)(void);

    /* ── Network info ─────────────────────────────── */
    /*
     * get_local_ip: get the device's current IP and netmask.
     *   ip_out   - host byte order IPv4 address (may be NULL)
     *   mask_out - host byte order netmask      (may be NULL)
     * Returns 0 on success, -1 if no interface is up.
     */
    int (*get_local_ip)(uint32_t *ip_out, uint32_t *mask_out);
    int (*setsockopt)(int fd, int level, int optname,
                      const void *optval, uint32_t optlen);
    /*
     * sock_select: wait until fd is readable or timeout expires.
     *   timeout_ms - max wait in milliseconds (0 = poll, -1 = infinite)
     * Returns 1 if fd is readable, 0 on timeout, -1 on error.
     * Wraps lwip_select() - guaranteed to work on all socket types.
     */
    int (*sock_select)(int fd, int timeout_ms);
    /*
     * get_arp_mac: lookup MAC address for an IP in the lwIP ARP cache.
     *   ip_host - target IPv4 in host byte order
     *   mac_out - 6-byte buffer, filled on success
     * Returns 0 if found, -1 if not in cache (host never pinged / unreachable).
     * After a successful ping the ARP cache is always populated.
     */
    int (*get_arp_mac)(uint32_t ip_host, uint8_t mac_out[6]);

    /* ── sock_bind ───────────────────────────────────── */
    /*
     * sock_bind: bind a socket to a local address/port.
     *   fd   - socket file descriptor
     *   addr - pointer to a sockaddr-compatible struct (e.g. espm_sock4_t)
     *   len  - sizeof(*addr)
     * Returns 0 on success, -1 on error.
     * Required for UDP servers (DNS spoof, etc.).
     */
    int  (*sock_bind)(int fd, const void *addr, uint32_t len);

    /* ── WiFi AP mode ─────────────────────────────── */
    /*
     * ap_start: create a SoftAP (APSTA mode, existing STA link preserved).
     *   ssid     - network name (max 32 chars)
     *   password - WPA2 passphrase (8-63 chars), NULL or "" = open network
     *   channel  - primary channel 1-13 (0 = use channel 6)
     *   max_conn - max simultaneous clients (1-4)
     * DHCP server starts automatically on 192.168.4.1/24.
     * Returns 0 on success, -1 on failure.
     */
    int  (*ap_start)(const char *ssid, const char *password,
                     uint8_t channel, uint8_t max_conn);
    /*
     * ap_stop: tear down the SoftAP, return to STA-only mode.
     * Returns 0 once back in STA mode, -1 if the switch failed (the AP is
     * then still up).
     */
    int  (*ap_stop)(void);
    /*
     * ap_get_clients: list currently associated STA clients.
     *   buf   - caller-allocated espm_sta_record_t[] (up to *count entries)
     *   count - in: capacity; out: number of entries written
     * Returns 0 on success, -1 on failure (AP not up).
     */
    int  (*ap_get_clients)(void *buf, uint16_t *count);

    /* ── WiFi offensive ─────────────────────────── */
    /*
     * wifi_80211_tx: inject a raw 802.11 frame on the current channel.
     *   buf        - complete 802.11 frame bytes (header + body)
     *   len        - frame length in bytes
     *   en_sys_seq - true: firmware rewrites sequence number field
     * Works in APSTA and STA modes; no promiscuous mode required.
     * Returns 0 on success, -1 on failure.
     */
    int  (*wifi_80211_tx)(const void *buf, int len, bool en_sys_seq);
    /*
     * wifi_set_channel: change the operating channel.
     *   channel - primary channel 1-13
     *   ht_mode - 0 = HT20, 1 = HT40+, 2 = HT40-
     * Returns 0 on success, -1 on failure.
     */
    int  (*wifi_set_channel)(uint8_t channel, uint8_t ht_mode);
    /*
     * wifi_set_mac: override the STA MAC address (locally-administered).
     *   mac - 6-byte MAC; bit 1 of byte 0 must be 1 (LA bit)
     * Effective immediately; reconnect to apply at association level.
     * Returns 0 on success, -1 on failure.
     */
    int  (*wifi_set_mac)(const uint8_t mac[6]);

    /* ── BLE ────────────────────────────────────── */
    /*
     * ble_scan: passive BLE scan for duration_ms milliseconds.
     *   results    - caller-allocated espm_ble_device_t[] array
     *   count      - in: array capacity; out: number of devices written
     * Blocking - call from a background task, not from a cmd handler.
     * Deduplicates by address (keeps strongest RSSI).
     * Returns 0 on success, -ETIMEDOUT if the stack never reported the end of
     * the scan (the discovery is cancelled and *count is 0), -1 if the BLE
     * stack is not available.
     */
    int  (*ble_scan)(uint32_t duration_ms, void *results, uint16_t *count);
    /*
     * ble_adv_start: start non-connectable BLE advertising.
     *   data     - raw advertisement payload (max 31 bytes)
     *   len      - payload length in bytes
     *   itvl_ms  - advertising interval in ms (min 20 ms)
     *   addr     - 6-byte static random address to use,
     *              NULL = generate fresh random address
     * Stops any ongoing advertising before starting.
     * Returns 0 on success, -1 on failure.
     */
    int  (*ble_adv_start)(const uint8_t *data, uint8_t len,
                          uint16_t itvl_ms, const uint8_t *addr);
    /*
     * ble_adv_stop: stop current BLE advertising.
     * Safe to call even if not advertising. Returns 0 always.
     */
    int  (*ble_adv_stop)(void);

    /*
     * ble_controller_init: start the BLE controller + NimBLE host.
     * Idempotent - safe to call multiple times.
     * Must be called before ble_scan, ble_adv_start, ble_connect.
     * Returns 0 on success, -1 on failure.
     *
     * ble_controller_deinit: stop the NimBLE host + release controller.
     * Call from espm_stop to free ~130 KB of RAM.
     */
    int  (*ble_controller_init)(void);
    void (*ble_controller_deinit)(void);

    /*
     * ble_connect: connect to a BLE peripheral (blocking).
     *   addr      - 6-byte device address (from scan results)
     *   addr_type - ESPM_BLE_ADDR_PUBLIC or ESPM_BLE_ADDR_RANDOM
     *   timeout_ms - max wait in milliseconds
     * Returns connection handle >= 0 on success, -1 on failure.
     * Use the returned handle for all subsequent GATT calls.
     *
     * ble_disconnect: terminate a connection.
     *   conn_handle - handle returned by ble_connect
     * Returns 0 on success, -1 on error.
     */
    int  (*ble_connect)(const uint8_t addr[6], uint8_t addr_type, uint32_t timeout_ms);
    int  (*ble_disconnect)(uint16_t conn_handle);

    /*
     * ble_gatt_discover: enumerate all primary services.
     *   conn_handle - from ble_connect
     *   services    - caller-allocated espm_ble_service_t[] array
     *   count       - in: capacity; out: number of services written
     * Returns 0 on success, -1 on error.
     *
     * ble_gatt_chars: enumerate characteristics of one service.
     *   start/end_handle - from espm_ble_service_t
     *   chars            - caller-allocated espm_ble_char_t[] array
     *   count            - in: capacity; out: number written
     * Returns 0 on success, -1 on error.
     */
    int  (*ble_gatt_discover)(uint16_t conn_handle, void *services, uint16_t *count);
    int  (*ble_gatt_chars)(uint16_t conn_handle, uint16_t start_handle,
                            uint16_t end_handle, void *chars, uint16_t *count);

    /*
     * ble_gatt_read: read a characteristic value.
     *   conn_handle - from ble_connect
     *   val_handle  - characteristic value handle (from espm_ble_char_t)
     *   buf         - caller-allocated output buffer
     *   len         - in: buffer capacity; out: bytes written
     * Returns 0 on success, -1 on error.
     *
     * ble_gatt_write: write a characteristic value (write-without-response
     *   if properties & 0x04, else write-with-response).
     *   val_handle  - characteristic value handle
     *   data / len  - bytes to write
     *
     * ALL the GATT operations above return 0 on success, and otherwise the
     * target's ATT error code, NEGATED: -0x02 Read Not Permitted,
     * -0x03 Write Not Permitted, -0x0D Invalid Attribute Value Length,
     * -0x05 Insufficient Authentication, and so on. -1 remains the generic
     * code when the failure is local (invalid argument, table busy, timeout)
     * and no ATT response was received.
     *
     * This code IS the most useful information an unknown device returns:
     * it says whether the write was understood, refused, or malformed. A
     * module that tests a target's robustness must read it, not settle for
     * "it failed".
     */
    int  (*ble_gatt_read)(uint16_t conn_handle, uint16_t val_handle,
                           void *buf, size_t *len);
    int  (*ble_gatt_write)(uint16_t conn_handle, uint16_t val_handle,
                            const void *data, size_t len);

    /*
     * ble_set_addr: override the BLE device address.
     *   addr - 6-byte static random address (top 2 bits of byte[5] must be 1)
     *   NULL = generate a fresh random address
     * Effective for next advertising / connection attempt.
     * Returns 0 on success, -1 on error.
     */
    int  (*ble_set_addr)(const uint8_t addr[6]);

    /* ── ARP injection ───────────────────────────── */
    /*
     * arp_send: inject a raw ARP frame on the WiFi STA interface.
     *   op   - 1 = REQUEST, 2 = REPLY
     *   smac - sender MAC (6 bytes); NULL = use our WiFi STA MAC
     *           Used as both Ethernet frame source and ARP SHA.
     *   sip  - sender IP (host byte order) - the IP being claimed
     *   dmac - target MAC (Ethernet dst and ARP THA)
     *   dip  - target IP (host byte order, ARP TPA)
     *
     * Poison (tell victim that gw_ip is at OUR MAC):
     *   arp_send(2, NULL, gw_ip, victim_mac, victim_ip)
     * Restore (tell victim the real gateway MAC):
     *   arp_send(2, gw_mac, gw_ip, victim_mac, victim_ip)
     *
     * Returns 0 on success, -1 on failure.
     */
    int (*arp_send)(uint8_t op, const uint8_t *smac, uint32_t sip,
                    const uint8_t *dmac, uint32_t dip);

    /* ── TCP server ────────────────────────────────── */
    /*
     * sock_listen: mark a bound TCP socket as passive (server).
     *   fd      - bound SOCK_STREAM socket
     *   backlog - max pending connections queue length
     * Returns 0 on success, -1 on error.
     */
    int (*sock_listen)(int fd, int backlog);
    /*
     * sock_accept: accept an incoming TCP connection.
     *   fd      - listening socket
     *   addr    - optional peer address output (NULL = ignored)
     *   addrlen - in/out: sizeof(*addr), NULL = ignored
     * Call sock_select() before to avoid indefinite blocking.
     * Returns client fd >= 0 on success, -1 on error.
     */
    int (*sock_accept)(int fd, void *addr, uint32_t *addrlen);

    /* ── NAPT ──────────────────────────────────────── */
    /*
     * napt_enable: enable or disable IPv4 NAT on the SoftAP interface.
     *   ip_host - gateway IP in host byte order (typically 0xC0A80401 = 192.168.4.1)
     *   enable  - non-zero to enable, 0 to disable
     * Requires CONFIG_LWIP_IP_FORWARD and CONFIG_LWIP_IPV4_NAPT in sdkconfig.
     * Call after ap_start() to give AP clients internet access via STA upstream.
     */
    void (*napt_enable)(uint32_t ip_host, int enable);

    /* ── Promiscuous sniffer ───────────────────────── */
    /*
     * promisc_start: enable 802.11 promiscuous mode and start frame capture.
     *   Returns 0, or -1 if the receive callback or the promiscuous mode
     *   itself was refused (nothing is captured then).
     * promisc_stop:  disable promiscuous mode.
     * promisc_read:  read next captured DATA frame into buf (up to max_len bytes).
     *   Returns frame length on success, -1 if ring is empty.
     * Ring drops frames silently when full - call promisc_read frequently.
     * Works on open APs (unencrypted frames); WPA2 frames appear encrypted.
     */
    int (*promisc_start)(void);
    int (*promisc_stop)(void);
    int (*promisc_read)(void *buf, int max_len);

    /* ── Sync primitives ───────────────────────────── */
    /*
     * mutex_create: create a FreeRTOS mutex (recursive-safe).
     *   Returns opaque handle, NULL on failure.
     * mutex_take: acquire the mutex.
     *   timeout_ms - max wait (0 = try once, UINT32_MAX = wait for ever).
     *   Returns 1 if acquired, 0 on timeout.
     * mutex_give: release the mutex. Only the task that took it may give it: a give from
     *   any other task is ignored.
     * mutex_delete: destroy the mutex and free its memory.
     *   Never delete a mutex that is currently held.
     * Mutexes, queues, sockets and caps_malloc blocks a module still holds when it is
     * unloaded or killed are released by the firmware (a bounded table: past 128 live
     * resources across all modules, the extra ones are the module's to release).
     */
    void    *(*mutex_create)(void);
    /*
     * CAREFUL: returns 1 on success and 0 on timeout - the opposite of every
     * other entry in this table, which return 0 for success. Writing
     * `if (mutex_take(m, 100) != 0) goto fail;` by analogy with its neighbours
     * gets you the exact opposite of what you meant, silently.
     */
    int      (*mutex_take)(void *handle, uint32_t timeout_ms);
    void     (*mutex_give)(void *handle);
    void     (*mutex_delete)(void *handle);

    /*
     * queue_create: create a FreeRTOS queue.
     *   len       - max number of items in the queue
     *   item_size - size of each item in bytes
     *   Returns opaque handle, NULL on failure.
     * queue_send: push an item to the back of the queue.
     *   timeout_ms - max wait if queue is full.
     *   Returns 0 on success, -1 if queue full after timeout.
     * queue_recv: pop the front item from the queue.
     *   timeout_ms - max wait if queue is empty.
     *   Returns 0 on success, -1 if queue empty after timeout.
     * queue_delete: destroy the queue and free memory.
     */
    void    *(*queue_create)(uint32_t len, uint32_t item_size);
    int      (*queue_send)(void *handle, const void *item, uint32_t timeout_ms);
    int      (*queue_recv)(void *handle, void *item, uint32_t timeout_ms);
    void     (*queue_delete)(void *handle);

    /* ── Random ────────────────────────────────────── */
    /*
     * random_bytes: fill buf with len bytes from the chip's hardware random
     * number generator (esp_random() underneath). ESP-IDF documents that output
     * as true random while Wi-Fi or Bluetooth is enabled and points to other
     * prerequisites otherwise, so on a board that runs neither, such as one that
     * talks through a modem alone, the quality of the bytes is not guaranteed:
     * this call does not promise cryptographic strength on every board in every
     * state (see docs/CRYPTO.md).
     * Use this instead of calling random() in a loop.
     */
    void     (*random_bytes)(void *buf, size_t len);

    /* ── Module-private NVS storage ───────────────── */
    /*
     * Key-value persistent store backed by NVS flash, private to the calling
     * module. The NVS namespace is the module's NAME, the one the registry
     * holds for it (15 characters at most), set automatically. The name of the
     * calling task plays no part.
     *
     * "The calling module" is the module that owns the calling task, resolved
     * as task_create() resolves it: the module's own task (init included), the
     * task the host firmware runs one of the module's command handlers on, or a
     * task made with task_create(), at any depth. So a module finds the same
     * values from its init, its handlers and its tasks, and again after it is
     * unloaded and loaded back or the board restarts, and two modules never
     * share a namespace. A caller that belongs to no module (a task of the
     * firmware itself) gets -1 and nothing is opened.
     *
     * What it is not: a security boundary, since a module is native code in
     * the firmware's address space. Only the default NVS partition is reached.
     * Values do not survive an erase of the NVS partition (provisioning a board
     * does one), and renaming a module leaves its values behind under the old
     * name. A module whose name is also a namespace the firmware uses ("espm",
     * "espilon-cfg") reads and writes that namespace: the name is fixed when the
     * module is signed.
     *
     * Keys are plain strings (max 15 chars, NVS limit).
     *
     * nvs_set: write a blob.  len must be > 0.
     *   Returns 0 on success, -1 on failure (flash full, NVS error, no calling
     *   module).
     * nvs_get: read a blob previously written with nvs_set.
     *   *len - in: capacity of buf; out: actual bytes written.
     *   Returns 0 on success, -1 if key not found, buf too small or no calling
     *   module.
     * nvs_del: delete a key.
     *   Returns 0 on success, -1 if key not found or no calling module.
     *
     * The three run inside a protected region (see modem_at, "Calls that are not
     * interrupted"): the NVS lock is the whole firmware's, and a task deleted while it holds
     * it would leave every later NVS access of any module waiting. They answer -1 for a module
     * that is being stopped.
     */
    int      (*nvs_set)(const char *key, const void *data, size_t len);
    int      (*nvs_get)(const char *key, void *buf, size_t *len);
    int      (*nvs_del)(const char *key);

    /* ── Crypto ────────────────────────────────────── */
    /*
     * hmac_sha256: compute HMAC-SHA256.
     *   key / klen  - HMAC key and its length in bytes
     *   data / dlen - message and its length in bytes
     *   out         - 32-byte output buffer (must be allocated by caller)
     * Returns 0 on success, -1 on error.
     */
    int      (*hmac_sha256)(const void *key, size_t klen,
                             const void *data, size_t dlen, void *out);

    /*
     * chacha20: ChaCha20 stream cipher (encrypt or decrypt - symmetric).
     *   key[32]    - 256-bit key
     *   nonce[12]  - 96-bit nonce (must be unique per (key, message) pair)
     *   counter    - initial 32-bit block counter (typically 0)
     *   in / len   - plaintext (or ciphertext) input
     *   out        - output buffer (may equal in for in-place operation)
     * Returns 0 on success, -1 on error.
     * Does NOT add an authentication tag - combine with hmac_sha256 if needed.
     */
    int      (*chacha20)(const uint8_t key[32], const uint8_t nonce[12],
                          uint32_t counter, const void *in, size_t len, void *out);

    /* ── UART ──────────────────────────────────────── */
    /*
     * uart_init: configure and install the UART driver for the given port.
     *   port    - UART port number (0, 1, or 2 depending on chip)
     *   baud    - baud rate (e.g. 115200, 9600)
     *   tx_pin  - GPIO number for TX (-1 = keep current / not connected)
     *   rx_pin  - GPIO number for RX (-1 = keep current / not connected)
     * Call once before uart_write/uart_read. Safe to call again to reconfigure.
     * Returns 0 on success, -1 on failure.
     *
     * uart_write: send len bytes. Blocks until all bytes are in the TX FIFO.
     *   Returns number of bytes written, -1 on error.
     *
     * uart_read: read up to len bytes, blocking for up to timeout_ms.
     *   Returns number of bytes read (may be 0 on timeout), -1 on error.
     */
    int      (*uart_init)(int port, uint32_t baud, int tx_pin, int rx_pin);
    int      (*uart_write)(int port, const void *data, size_t len);
    int      (*uart_read)(int port, void *buf, size_t len, uint32_t timeout_ms);

    /* ── I2C ───────────────────────────────────────── */
    /*
     * i2c_init: configure and install the I2C master driver.
     *   port    - I2C port number (0 or 1)
     *   sda_pin - GPIO for SDA
     *   scl_pin - GPIO for SCL
     *   freq_hz - clock frequency in Hz (e.g. 100000, 400000)
     * Returns 0 on success, -1 on failure.
     *
     * i2c_write: write len bytes to device at 7-bit address addr.
     *   Returns 0 on success (ACK received), -1 on error/NACK.
     *
     * i2c_read: read len bytes from device at 7-bit address addr.
     *   Returns number of bytes read on success, -1 on error.
     */
    int      (*i2c_init)(int port, int sda_pin, int scl_pin, uint32_t freq_hz);
    int      (*i2c_write)(int port, uint8_t addr, const void *data, size_t len);
    int      (*i2c_read)(int port, uint8_t addr, void *buf, size_t len);

    /* ── Utilities ─────────────────────────────────── */
    /*
     * icmp_ping: send a single ICMP echo request and wait for a reply.
     *   ip_host    - target IPv4 address in host byte order
     *   timeout_ms - max wait in milliseconds
     * Returns RTT in milliseconds on success (minimum 1), -1 on timeout/error.
     */
    int      (*icmp_ping)(uint32_t ip_host, uint32_t timeout_ms);

    /*
     * wifi_get_ap_info: query the currently associated AP (STA mode).
     *   bssid_out - 6-byte buffer filled with AP BSSID (may be NULL)
     *   ssid_out  - 33-byte buffer filled with AP SSID, null-terminated (may be NULL)
     *   ch_out    - pointer filled with primary channel (may be NULL)
     *   rssi_out  - pointer filled with RSSI in dBm (may be NULL)
     * Returns 0 if associated, -1 if not connected or error.
     */
    int      (*wifi_get_ap_info)(uint8_t bssid_out[6], uint8_t *ssid_out,
                                  uint8_t *ch_out, int8_t *rssi_out);

    /*
     * task_notify_by_name: send a FreeRTOS task notification to a named task.
     *   task_name - exact task name (as passed to task_create)
     *   value     - 32-bit notification value
     * The target task must call task_notify_wait() to receive.
     * Returns 0 on success, -1 if no task with that name exists.
     */
    int      (*task_notify_by_name)(const char *task_name, uint32_t value);

    /* ── Server-channel crypto ──────────────────────────────────────────────────── */
    /*
     * crypto_encrypt: ChaCha20-Poly1305 AEAD encrypt using the device's
     *   derived session key.
     *   out layout: nonce[12] || ciphertext[plain_len] || tag[16]
     *   out_cap must be >= plain_len + 28.
     * Returns total output length, or -1 on error.
     *
     * crypto_decrypt: verify and decrypt an AEAD frame.
     *   in layout:  nonce[12] || ciphertext[N] || tag[16]
     *   in_len must be >= 28.
     * Returns plaintext length, or -1 on auth failure.
     */
    int      (*crypto_encrypt)(const void *plain, size_t plain_len,
                                void *out, size_t out_cap);
    int      (*crypto_decrypt)(const void *in, size_t in_len,
                                void *out, size_t out_cap);

    /* ── WiFi lifecycle (for GPRS boards) ──────────────── */
    /*
     * wifi_init_sta: bring the WiFi radio up in STA mode: initialise it if it
     * is not, set STA mode if no mode is set, start it. A step that already
     * holds is skipped, so calling it on a radio that is up changes nothing.
     * Returns 0 once the radio is up, -1 if a step fails (the radio is then
     * not up) or on a build without WiFi.
     * Must be called before any wifi_scan / promisc / 802.11_tx on GPRS boards.
     */
    int      (*wifi_init_sta)(void);
    /*
     * wifi_deinit: stop and deinitialise the WiFi radio.
     * Frees ~30 KB of heap. Safe to call when already down (no-op).
     * The GPRS/PPP connection is not affected.
     */
    int      (*wifi_deinit)(void);

    /* ── Cellular modem ─────────────────────────────────── */
    /*
     * modem_at: send a raw AT command and read the response.
     *   cmd      - null-terminated AT command string (e.g. "AT+CSQ")
     *   resp     - output buffer for the modem response (not NULL)
     *   resp_len - capacity of resp in bytes (not 0). The response is cut to resp_len - 1
     *              bytes and always ends with a NUL; the rest of resp is zeroed.
     *   timeout_ms - maximum wait time in milliseconds, at most ESPM_MODEM_TIMEOUT_MAX_MS
     *              (120000). A larger value is refused (-1, nothing is sent), never cut.
     * Returns 0 on success; -1 if the modem is not available, resp is NULL, resp_len is 0,
     * timeout_ms is above the maximum, the module is being stopped, or the command failed or
     * timed out (resp then holds whatever the modem sent, if anything).
     * Only available on GPRS firmware builds (CONFIG_NETWORK_GPRS).
     *
     * Calls that are not interrupted. modem_at, modem_signal, modem_sms_send, nvs_set, nvs_get
     * and nvs_del run inside a protected region. While the calling task is in one, for at most
     * 300000 ms, nothing deletes the task: not the module's watchdog (its deadline is pushed
     * out for the length of the call, and the return feeds it), not mod_stop (it answers
     * "busy" and the stop is asked again; the module sees the stop with should_exit() once the
     * call returns), not the firmware's recycling of its command worker, and the module is not
     * freed under it. A request that was turned away is not remembered: mod_stop answered
     * "busy", and asking again is the caller's. What lasts is the state of the module: if it
     * was taken down while the call ran (a fault of another task of the module, for one), it
     * is dying, and its main task ends when the call returns instead of going back into module
     * code; the module is not freed while that task is inside the call. Past 300000 ms the
     * protection ends: a killer that asks then deletes the task, because a task stuck that
     * long in a driver has lost its lock whatever is done. The reason is that a task deleted inside the driver leaves the
     * modem's command lock, or the NVS lock, taken for good: every later modem or NVS call of
     * any module, and the firmware's own GPRS reconnection, would wait for it. The other
     * calls (messages, sockets, the console) carry no such promise.
     *
     * Where the 300000 ms start. They count from the moment the task enters the call, and the
     * wait for the modem's command lock is INSIDE the call: esp_modem takes that lock itself,
     * ESPM cannot see when, and a call that had to wait W ms behind another command (a module's,
     * or the firmware's own GPRS code) is protected for 300000 - W ms only. One earlier holder
     * (at most 127000 ms) leaves the longest call whole, 127000 + 127000 < 300000; with two or
     * more in front of it the protection can lapse before the call ends. This is a limit, not a
     * choice: the bound was written for a task stuck in the driver and counts from the entry.
     * No module of the tree calls modem_* today.
     */
    int      (*modem_at)(const char *cmd, char *resp, size_t resp_len,
                          uint32_t timeout_ms);
    /*
     * modem_signal: query signal quality and operator.
     *   rssi_out  - RSSI in dBm (may be NULL)
     *   oper_out  - operator name, null-terminated (may be NULL, buf >= 32 bytes)
     * Returns 0 on success, -1 if modem not available or the module is being stopped.
     * Up to 3 s for the signal and 5 s for the operator, as one protected region (see modem_at).
     */
    int      (*modem_signal)(int *rssi_out, char *oper_out);
    /*
     * modem_sms_send: send an SMS message.
     *   number  - destination phone number (international format, e.g. "+33612345678"):
     *             an optional '+' first, then digits, at least one, and nothing else,
     *             1 to 20 characters in all
     *   message - null-terminated UTF-8 message text, at most 160 BYTES (a multi-byte
     *             character counts for all of its bytes), holding no Ctrl-Z (0x1A) and
     *             no ESC (0x1B): the modem reads the first as the end of the text and
     *             the second as its cancellation
     * Returns 0 on success, -1 on error, including a modem that refuses text
     * mode (nothing is sent to it then). A number that is not of that form (an empty
     * one, a '+' alone, a space, a letter or a ';' in it) or has more than 20
     * characters, and a text of more than 160 bytes or holding Ctrl-Z or ESC, are
     * refused the same way (-1), before the modem is addressed: nothing is sent,
     * nothing is cut short, nothing is removed.
     * 160 bytes is the most this call accepts, not a promise that every such text
     * goes out: in the GSM 7-bit alphabet '{' '}' '[' ']' '~' '\' '|' '^' take two
     * septets, so 160 bytes holding some of them exceed the 160 septets of one
     * message. The call does not count septets: it is the modem that refuses such a
     * text, after it was sent the text mode and the destination (-1 as well).
     *
     * Blocking, and the watchdog. The call takes no timeout and can block for up to
     * 127 s: 2 s for the text mode, then, inside the driver (esp_modem 1.4.2, send_sms),
     * up to 5 s for the '>' prompt of AT+CMGS and up to 120 s for the network's answer to
     * the text. Those two times are fixed in the driver, and a call that finds the modem
     * busy with another command waits for it first, with no limit of its own.
     * The call runs inside a protected region (see modem_at, "Calls that are not
     * interrupted"), after the argument checks and for both exchanges, the text mode and the
     * send. The module's watchdog is fed only by watchdog_feed(), and the main task cannot
     * feed it from inside this call, so the registry pushes its deadline out for the length
     * of the call and feeds it when the call returns: a module loaded with the default
     * 30000 ms is not declared hung in the middle of a send, and nothing deletes the task
     * inside the driver, which holds the modem's command lock, for up to 300000 ms. A module
     * no longer needs a watchdog timeout above 127000 ms, as this header used to advise. A
     * send that has not returned after 300000 ms is stuck in the driver, and loses the
     * protection. Read from the sources of ESPM and of esp_modem 1.4.2, not measured on a
     * board.
     */
    int      (*modem_sms_send)(const char *number, const char *message);

    /* ── Version ───────────────────────────────────────── */
    /* New entries go at the END of the table. Anything inserted in the middle
     * shifts every offset after it, and every already-compiled module breaks
     * silently. */

    /* api_version: DATA field, not a syscall. Holds ESPM_API_VERSION as the
     * firmware was built; the loader compares it to the module's
     * espm_required_api. It sits mid-table (after 107 function pointers), so
     * it must never move: everything below it is positioned relative to it. */
    uint32_t  api_version;

    /* ── Appended after api_version ────────────────────
     * Strictly appended: api_version and every entry before it keep the offset
     * they had, so a module compiled earlier still finds everything where it
     * expects. Inserting anywhere else shifts the offsets after it and breaks
     * every already-compiled module silently. */

    /* Busy-wait below the millisecond. delay_ms() yields; this one does not, so
     * it holds the CPU for the whole duration - that is the point, and it is
     * why the firmware caps it. Above the cap the call is clamped, never
     * refused, so a module cannot wedge the device by asking for a minute. */
    void      (*delay_us)(uint32_t us);

    /* String and memory helpers. Modules used to declare these extern and let
     * the loader's symbol resolver find them - mod_redteam still does. That
     * resolver is an unbounded list: an external symbol resolves anywhere in
     * firmware IRAM with nothing checking it. Routing them through the table
     * closes that back door.
     * Every length below comes from the module and is used as-is by the
     * underlying libc call, exactly as it would be if the module called libc
     * directly. These add no attack surface the resolver did not already
     * expose; they make it explicit and bounded to this list. */
    size_t    (*strlen)(const char *s);
    int       (*strcmp)(const char *a, const char *b);
    int       (*strncmp)(const char *a, const char *b, size_t n);
    void     *(*memcpy)(void *dst, const void *src, size_t n);
    void     *(*memset)(void *dst, int c, size_t n);
    int       (*memcmp)(const void *a, const void *b, size_t n);

    /* Encoding. Every module that reports binary data currently writes its own
     * hex or base64 loop. out_size is the caller's buffer size and is honoured:
     * these truncate rather than overflow, and return the length written. */
    int       (*hex_encode)(const uint8_t *in, size_t in_len,
                            char *out, size_t out_size);
    int       (*base64_encode)(const uint8_t *in, size_t in_len,
                               char *out, size_t out_size);

    /* ── Cooperative stop ────────────────────────────────────────────────────────────────────
     *
     * should_exit: has this module been asked to stop?
     *
     * Any long-running loop should poll it and return when it turns true -
     * background tasks created with task_create() above all, because the
     * registry cannot stop them any other way. Answers for whichever module
     * owns the calling task, at any nesting depth.
     *
     * A stop is never abandoned: a loop that never polls this runs to its
     * natural end, and the module is freed when the last context leaves it.
     * Until then the module is listed ORPHANED, a transient state: if the loop
     * never ends, the memory and the registry slot stay taken (only 8 slots)
     * until it does or the board restarts. After a BUSY answer the stop stays
     * pending and the main task comes back to the module with this true when
     * it leaves its region.
     *
     * Appended at the very end of the table on purpose. Inserting anywhere
     * else shifts every following position and silently breaks every module
     * already compiled against the old layout.
     */
    bool      (*should_exit)(void);

    /* ── GATT client suite ──────────────────────────────────────────────────────
     *
     * Appended at the end, after should_exit, for the same reason as it:
     * inserting elsewhere shifts every following position.
     *
     * ble_gatt_subscribe: enable notifications or indications on a
     *   characteristic.
     *   cccd_handle - handle of the configuration descriptor (CCCD). On most
     *                 devices this is val_handle + 1, but nothing guarantees
     *                 it: enumerate rather than assume.
     *   notify / indicate - 0 or 1. Both zero unsubscribes.
     *   Returns 0, or the ATT error code in negative form.
     *
     * ble_gatt_notify_poll: retrieve the next received notification.
     *   Subscribing is pointless without polling: the ABI is synchronous,
     *   a module loops and calls this.
     *   val_handle - on output, the characteristic the data came from
     *   buf / len  - on input the capacity, on output the bytes written
     *   timeout_ms - 0 to not wait
     *   Returns 0 if a notification was retrieved, -1 if none arrived
     *   within the timeout. The internal buffer holds 4 notifications;
     *   beyond that the oldest are lost. The firmware counts the losses, but no
     *   syscall reports the count, so a module that must not miss one polls
     *   often enough.
     *
     * ble_gatt_set_timeout: change the timeout for GATT operations.
     *   ms - 0 restores the default of 10 s.
     *   A module testing a target wants 200 ms to quickly see if it does not
     *   respond; enumeration on a slow device wants thirty. A hard-coded
     *   value serves neither well.
     */
    int       (*ble_gatt_subscribe)(uint16_t conn_handle, uint16_t cccd_handle,
                                     uint8_t notify, uint8_t indicate);
    int       (*ble_gatt_notify_poll)(uint16_t *val_handle, void *buf,
                                       size_t *len, uint32_t timeout_ms);
    int       (*ble_gatt_set_timeout)(uint32_t ms);

    /* ── USB device ──────────────────────────────────────────────────────────────
     *
     * Appended at the very end of the table, after ble_gatt_set_timeout, for
     * the same reason every previous addition was: inserting anywhere else
     * shifts every following offset and silently breaks every module already
     * compiled against the old layout. Only ESP32-S3 has USB-OTG;
     * usb_dev_config() returns USB_ERR_NO_HARDWARE elsewhere. Single owner:
     * the second module to call usb_dev_config() while one is already
     * configured gets USB_ERR_ALREADY.
     *
     * These 17 pointers are filled by the host firmware, which owns the USB
     * driver: this header only fixes their shape. A host that fills none of
     * them still refuses cleanly: espm_syscall_defaults.c points each slot at
     * a function that returns -ENOSYS, so a call never jumps to address 0.
     */

    /* ── Lifecycle (5) ── */
    int (*usb_dev_config)(const espm_usb_desc_t *desc, uint32_t classes);
    int (*usb_dev_start)(void);
    int (*usb_dev_stop)(void);
    int (*usb_dev_mounted)(void);
    /*
     * usb_dev_poll_event: block up to timeout_ms waiting for the next USB
     * event, filling *out. Feeds the watchdog internally and integrates a
     * FreeRTOS task notification on notification INDEX 0 - the same index
     * the registry uses for its stop signal (xTaskNotifyGive index 0, see
     * espm_registry.c). Re-check should_exit() and usb_dev_mounted() after
     * every return (event or timeout) and return promptly (<50ms) once a
     * stop is pending. Returns 0 if *out was filled, USB_ERR_TIMEOUT if the
     * timeout elapsed with nothing to report.
     */
    int (*usb_dev_poll_event)(espm_usb_evt_t *out, uint32_t timeout_ms);

    /* ── HID (4) ── */
    int (*usb_hid_add)(const espm_usb_hid_report_desc_t *report_desc);
    int (*usb_hid_ready)(void);
    /*
     * usb_hid_send: send one HID input report, at most 64 bytes, on report_id.
     * Returns USB_OK once the report is queued on the interrupt IN endpoint,
     * USB_ERR_NOT_READY if the device is not mounted or usb_hid_add() gave it no
     * report descriptor, USB_ERR_PARAM if len is above 64, USB_ERR_BUSY if the
     * endpoint is full or not ready (nothing was queued: try again later).
     */
    int (*usb_hid_send)(uint8_t report_id, const void *data, size_t len);
    /*
     * usb_hid_poll_output: wait up to timeout_ms for the next HID OUTPUT
     * report from the host (e.g. keyboard LED state). *rid receives the
     * report id it arrived on. Returns bytes written to buf (may be 0),
     * or a negative USB_ERR_* on timeout/error - same idiom as uart_read.
     */
    int (*usb_hid_poll_output)(uint8_t *rid, void *buf, size_t max,
                               uint32_t timeout_ms);

    /* ── MSC (2) ── */
    /*
     * usb_msc_add: declare MSC geometry (block_count blocks of block_size
     * bytes each). Zeros all crafted-block index. Returns 0 on success,
     * USB_ERR_ALREADY if already active, USB_ERR_PARAM if block_size not in
     * [512, 4096], USB_ERR_NOMEM if internal alloc fails.
     */
    int (*usb_msc_add)(uint32_t block_count, uint16_t block_size);

    /*
     * usb_msc_set_block: declare a single block at LBA; firmware copies
     * exactly len bytes into its internal buffer. len MUST be <= block_size;
     * if len < block_size, trailing bytes read as zero. Returns 0 on success,
     * USB_ERR_NOT_CONFIGURED if usb_msc_add() not called, USB_ERR_PARAM if
     * LBA >= block_count or len > block_size, USB_ERR_NOMEM if hitting
     * 256-crafted-block limit. Module can call repeatedly for same LBA
     * (overwrites prior); overwrites NOT counted against limit.
     */
    int (*usb_msc_set_block)(uint32_t lba, const void *data, uint16_t len);

    /* ── CDC (3) ── */
    int (*usb_cdc_add)(void);
    int (*usb_cdc_write)(const void *data, size_t len);
    int (*usb_cdc_read)(void *buf, size_t max, uint32_t timeout_ms);

    /* ── NET (3) ── */
    int (*usb_net_add)(const uint8_t mac[6]);
    int (*usb_net_rx)(void *frame, size_t max, uint32_t timeout_ms);
    int (*usb_net_tx)(const void *frame, size_t len);

    /* ── USB raw ─────────────────────────────────────────────────────────────────
     *
     * Appended after usb_net_tx, for the same append-only reason as every
     * block above it: inserting anywhere else shifts every following offset
     * and silently breaks every module already compiled against the old
     * layout. Fully declarative: no callback into module code.
     *
     * DECLARE/APPLY, not callback: a module pre-declares data (descriptors,
     * a control-response table, a default fallback, a malformation spec).
     * The firmware matches and applies that data inside the TinyUSB task
     * without ever calling into module code from that task. The module only
     * ever runs in its own task, observing via usb_raw_poll_setup() and
     * re-declaring for the next round - the same isolation guarantee the
     * panic/unload fix already proved for the rest of ESPM.
     *
     * These 9 pointers are filled with USB_ERR_NOT_READY stubs by this
     * component (espm_syscall.c) until the host firmware overrides them with
     * its own TinyUSB engine - same NULL-vs-stub concern as the USB device
     * block above, resolved the same way: refuse politely instead of jumping
     * to address 0.
     */

    /*
     * usb_raw_set_descriptors: replace the device/config/string descriptors
     * with these, verbatim, passed on to TinyUSB's tud_descriptor_*_cb.
     * Firmware COPIES every buffer at call time - the module's pointers do
     * not need to stay valid afterward (no dangling pointer post-unload).
     * At most 3 string descriptors (string_count <= 3). A larger count is
     * refused with USB_ERR_PARAM (-3) and NOTHING is copied, the device and
     * configuration descriptors included, so a corrected call can follow at
     * once (it is not met by USB_ERR_ALREADY).
     * Returns USB_ERR_ALREADY if descriptors are already set for this
     * device, USB_ERR_PARAM if string_count is above 3 or a descriptor is
     * rejected as malformed (for the configuration descriptor, an
     * inconsistent wTotalLength), USB_OK otherwise.
     */
    int (*usb_raw_set_descriptors)(const uint8_t *device_desc, size_t device_desc_len,
                                    const uint8_t *config_desc, size_t config_desc_len,
                                    const uint8_t **string_descs, const size_t *string_lens,
                                    uint16_t string_count);

    /*
     * usb_raw_declare_control: pre-declare the response for one exact SETUP
     * tuple (match->bmRequestType/bRequest/wValue/wIndex, no wildcard).
     * Only VENDOR-type control requests (bits 6..5 of bmRequestType = 0b10)
     * that a module has declared are served from this table. Standard and
     * class requests are never answered by a declaration (the USB stack
     * handles the standard ones itself), the reserved type is refused with a
     * STALL, and a vendor request that matches no declaration gets the
     * default action (usb_raw_declare_default; STALL unless changed).
     * Firmware COPIES resp->response at call time. When a later incoming
     * vendor SETUP packet matches bit-for-bit, the firmware sends the declared
     * response from inside the TinyUSB task - no module code runs; if
     * resp->response_len exceeds the host's wLength the firmware truncates.
     * Declaring the same match tuple again replaces the response served for
     * it: the last declaration wins.
     * Returns USB_ERR_NOMEM if the declaration table is full (~256 entries)
     * and the tuple is not already held (a replacement takes no new entry),
     * USB_OK otherwise.
     */
    int (*usb_raw_declare_control)(const espm_usb_setup_match_t *match,
                                    const espm_usb_control_response_t *resp);

    /*
     * usb_raw_declare_default: purely declarative fallback for any VENDOR-type
     * SETUP that matches no usb_raw_declare_control() entry. NOT a callback: no
     * module code ever runs inside the TinyUSB task. Pass NULL to reset to
     * the firmware default (USB_RAW_STALL). Firmware COPIES resp->response
     * at call time, same as usb_raw_declare_control. Returns USB_OK.
     */
    int (*usb_raw_declare_default)(const espm_usb_control_response_t *resp);

    /*
     * usb_raw_endpoint_write / usb_raw_endpoint_read: raw bulk/interrupt
     * endpoint I/O, valid once usb_raw_mode(1) is active. ep_addr's high bit
     * selects direction (0x81 = IN 1, 0x01 = OUT 1).
     * write returns bytes written or a negative USB_ERR_*.
     * read returns bytes read, or USB_ERR_TIMEOUT if timeout_ms elapses
     * with nothing received.
     */
    int (*usb_raw_endpoint_write)(uint8_t ep_addr, const void *data, size_t len);
    int (*usb_raw_endpoint_read)(uint8_t ep_addr, void *buf, size_t max, uint32_t timeout_ms);

    /*
     * usb_raw_poll_setup: report the next incoming SETUP packet to the
     * CALLING MODULE'S OWN TASK. Deliberately not named usb_dev_poll_event -
     * that existing syscall reports device-level mount/suspend/... events
     * (espm_usb_evt_t) and is a distinct stream; this one reports raw SETUP
     * packets so a RAW-mode module can observe -> re-declare in a loop
     * without ever running inside the TinyUSB task. timeout_ms = 0 is
     * non-blocking. Returns USB_OK with *out filled, USB_ERR_NOT_CONFIGURED
     * if RAW mode / enumeration is not up, or USB_ERR_TIMEOUT if nothing
     * arrived in time.
     */
    int (*usb_raw_poll_setup)(espm_usb_setup_t *out, uint32_t timeout_ms);

    /*
     * usb_raw_mode: switch the device between RAW (1) and class (0) mode.
     * Atomic on the mode flag only, like usb_dev_config()'s ownership flag.
     * Returns USB_ERR_ALREADY once usb_dev_start() has installed the USB
     * stack, whether the host is enumerating the device or not (the mode is
     * frozen from then on: set it BEFORE usb_dev_start()), USB_OK once
     * switched. It does not return USB_ERR_BUSY.
     */
    int (*usb_raw_mode)(int enable);

    /*
     * usb_raw_enum_reset: force the host to re-enumerate, e.g. after
     * usb_raw_set_descriptors() changes descriptors post-mount.
     * Returns USB_OK.
     */
    int (*usb_raw_enum_reset)(void);

    /*
     * usb_class_declare_malformation: pre-declare a mutation. Firmware
     * applies it exactly once, inside the TinyUSB task, to the NEXT class
     * response for class_id (one of USB_CLASS_HID/MSC/CDC/NET) - then
     * consumes and clears it; re-declare for the next mutated response.
     * No module code runs during application. Returns USB_ERR_PARAM if
     * class_id is not a single known USB_CLASS_* flag, USB_OK otherwise.
     */
    int (*usb_class_declare_malformation)(uint32_t class_id,
                                           const espm_usb_malform_spec_t *spec);

    /* ── USB host liveness ───────────────────────────────────────────────────────
     *
     * Appended after usb_class_declare_malformation, for the same append-only
     * reason as every block above it: inserting anywhere else shifts every
     * following offset and silently breaks every module already compiled
     * against the old layout.
     *
     * Observes host presence and timing of transitions without module-code
     * callbacks inside the TinyUSB task (declarative only, consistent with
     * the isolation guarantee of the USB raw layer). The host firmware fills
     * the slot (it owns tud_mount_cb() and tud_umount_cb()); without one the
     * slot refuses with -ENOSYS (espm_syscall_defaults.c).
     */
    int (*usb_query_liveness)(espm_usb_liveness_t *out);

    /* ── MSC streaming ───────────────────────────────────────────────────────────
     *
     * Appended after usb_query_liveness, for the same append-only reason as
     * every block above: inserting anywhere else shifts every following offset
     * and silently breaks every module already compiled against the old layout.
     *
     * Syscalls for demand-fetch MSC streaming: module polls pending read
     * requests (from read10 cache misses), fills blocks, firmware manages
     * sparse cache eviction and read10 blocking synchronisation.
     */

    /*
     * usb_msc_get_pending_read: retrieve the next pending read request from
     * the firmware queue (populated when read10 has a cache miss). Non-blocking.
     *   out_lba_list  - caller-allocated uint32_t[max_count] array
     *   out_count     - out: number of LBAs written (may be 0 if queue empty)
     *   max_count     - capacity of out_lba_list (suggest 32)
     * Returns 0 on success (even if *out_count == 0, no error).
     * Returns USB_ERR_NOT_CONFIGURED if usb_msc_add() not called.
     * ALWAYS call this from the module task that called usb_msc_add, inside
     * a notification handler or a polling loop waiting on usb_dev_poll_event().
     */
    int (*usb_msc_get_pending_read)(uint32_t *out_lba_list, uint16_t *out_count, uint16_t max_count);

    /*
     * usb_msc_wait_block_ready: block until ANY pending read request is
     * fulfilled, or timeout expires. Allows simpler polling: call this to
     * sleep until the next demand-fetch notification, instead of spinning on
     * get_pending_read().
     *   timeout_ms - max wait in milliseconds (0 = non-blocking, -1 = forever)
     * Returns 0 if a pending read request arrived (call get_pending_read to
     * fetch it). Returns USB_ERR_TIMEOUT if timeout expired with no request.
     * Returns USB_ERR_NOT_CONFIGURED if usb_msc_add() not called.
     */
    int (*usb_msc_wait_block_ready)(uint32_t timeout_ms);
    /* ── Bus and signal families: SPI, ADC, TWAI, RMT, 1-Wire, slave roles,
     * UART framing, DAC, PWM, PCNT, GPIO group. Appended after
     * usb_msc_wait_block_ready, 40 slots in this order. Each slot starts as a
     * refusal (-ENOSYS, espm_syscall_defaults.c) and espm_syscall_init gives 38
     * of them an implementation, which may still refuse on a chip that lacks the
     * peripheral. gpio_set_mask and gpio_get_mask keep the refusal on every
     * chip. ── */

    /* SPI master, UART write with timeout, I2C combined transfer */
    int (*spi_init)(int host, int mosi_pin, int miso_pin, int sclk_pin,
                    uint32_t clock_hz, uint8_t mode);
    int (*spi_transfer)(int host, int cs_pin, const void *tx, void *rx,
                        size_t len, uint32_t timeout_ms);
    int (*uart_write_timeout)(int port, const void *data, size_t len,
                              uint32_t timeout_ms);
    int (*i2c_xfer)(int port, uint8_t addr, const void *wbuf, size_t wlen,
                    void *rbuf, size_t rlen, uint32_t timeout_ms);

    /* ADC */
    int (*adc_init)(int unit, int channel, int atten);
    int (*adc_read_raw)(int unit, int channel);
    int (*adc_read_mv)(int unit, int channel);

    /* TWAI / CAN */
    int (*twai_init)(int controller, int tx_pin, int rx_pin, uint32_t bitrate_bps);
    int (*twai_send)(int controller, uint32_t id, const void *data, size_t len,
                     bool extended, bool rtr, uint32_t timeout_ms);
    int (*twai_recv)(int controller, uint32_t *out_id, void *out_data,
                     size_t *out_len, bool *out_extended, bool *out_rtr,
                     uint32_t timeout_ms);
    int (*twai_get_status)(int controller, int *out_state,
                           uint32_t *out_tx_err_count, uint32_t *out_rx_err_count);
    int (*twai_recover)(int controller);

    /* RMT */
    int (*rmt_tx_init)(int channel, int gpio_pin, uint32_t resolution_hz);
    int (*rmt_tx_symbols)(int channel, const espm_rmt_symbol_t *symbols,
                          size_t count, uint32_t timeout_ms);
    int (*rmt_rx_init)(int channel, int gpio_pin, uint32_t resolution_hz,
                       uint32_t min_ns, uint32_t max_ns);
    int (*rmt_rx_symbols)(int channel, espm_rmt_symbol_t *out_symbols,
                          size_t *inout_count, uint32_t timeout_ms);

    /* 1-Wire (rides on two RMT channels, no resource bit of its own) */
    int (*onewire_init)(int line, int gpio_pin);
    int (*onewire_reset)(int line);
    int (*onewire_write_byte)(int line, uint8_t byte);
    int (*onewire_read_byte)(int line);
    int (*onewire_search_rom)(int line, uint8_t *out_roms, size_t max_roms);

    /* I2C slave */
    /*
     * !! LIMITS OF THE I2C SLAVE !!
     * It rides on the LEGACY ESP-IDF I2C driver (the only one compatible with the
     * I2C master). That driver gives NO completeness guarantee:
     *   1. RX LOSS IS SILENT. When the 256-byte RX ring is full the NEWEST bytes
     *      are dropped (the ISR ignores the ring's return value), with no counter
     *      and no error: -EOVERFLOW is NEVER returned by i2c_slave_*. Call
     *      i2c_slave_poll_write() in a tight loop with a short delay (10-50 ms).
     *   2. NO TRANSACTION BOUNDARY. poll_write does not say where a master write
     *      ends; rebuild framing yourself (e.g. first byte = register pointer).
     *   3. TX UNDERRUN IS UNSPECIFIED. If the master reads more than was queued,
     *      what it receives (last byte? 0x00? stretched clock?) is NOT specified
     *      and was never measured: do not rely on it. No 0xFF padding exists.
     *   4. set_response() APPENDS to a 256-byte TX ring and there is NO flush: a
     *      queued response cannot be withdrawn or replaced. Queue ONE response per
     *      expected transaction and queue the next only once it was served.
     *      A repeated-START sensor emulation with tight timing is out of contract.
     *   5. poll_write() collects for the WHOLE timeout (up to max bytes), it does
     *      not return at the first byte. A return == max means "maybe more".
     * Verified on the host against a model of the driver only; not measured on silicon. */
    int (*i2c_slave_init)(int port, uint8_t addr7, int sda_pin, int scl_pin);
    int (*i2c_slave_set_response)(int port, const void *data, size_t len);
    int (*i2c_slave_poll_write)(int port, void *buf, size_t max, uint32_t timeout_ms);

    /* SPI slave */
    /* One transaction at a time, no queue: arm -> poll_result (-ETIMEDOUT keeps it
     * armed, call again). poll_result: 0 frame ok (*out_len = bytes the master
     * clocked), -EOVERFLOW master clocked more than max(tx_len, rx_capacity)
     * (*out_len = rx_capacity, truncated), -EPROTO frame cut inside a byte (only
     * whole bytes counted), -ENOENT nothing armed. The hardware CS is mandatory.
     * A master that clocks BEFORE arm gives a lost/corrupt frame the driver does
     * not report: synchronise out of band (e.g. gpio_set). A role open as
     * master answers -ENOTSUP here, and slave answers -ENOTSUP to spi_transfer. */
    int (*spi_slave_init)(int host, int mosi_pin, int miso_pin, int sclk_pin,
                          int cs_pin, uint8_t mode);
    int (*spi_slave_arm)(int host, const void *tx, size_t tx_len, size_t rx_capacity);
    int (*spi_slave_poll_result)(int host, void *rx_buf, size_t rx_max,
                                 size_t *out_len, uint32_t timeout_ms);

    /* UART framing */
    /* uart_init_ex opens the port WITH an event queue (a port opened by uart_init
     * answers uart_poll_event -ENOTSUP, and the two inits do not mix: -EBUSY).
     * uart_read/uart_write stay legal on an init_ex port. send_break: all of
     * data goes out, then TX is held low break_bits bit times (len 1..256,
     * break_bits 1..255, -ERANGE if the estimate is over 5 s, nothing sent). */
    int (*uart_init_ex)(int port, uint32_t baud, int tx_pin, int rx_pin,
                        uint8_t data_bits, uint8_t parity, uint8_t stop_bits);
    int (*uart_send_break)(int port, const void *data, size_t len, int break_bits);
    int (*uart_poll_event)(int port, uint8_t *evt_type, uint32_t timeout_ms);

    /* DAC */
    int (*dac_init)(int channel);
    int (*dac_write)(int channel, uint8_t value);

    /* PWM / LEDC */
    int (*pwm_init)(int channel, int pin, uint32_t freq_hz, uint8_t resolution_bits);
    int (*pwm_set_duty)(int channel, uint32_t duty);
    int (*pwm_stop)(int channel, int idle_level);

    /* pulse counter */
    int (*pcnt_init)(int unit, int pin_a, int pin_b, int mode);
    int (*pcnt_get_count)(int unit, int16_t *out_count);
    int (*pcnt_clear)(int unit);

    /* GPIO group (no resource bit: nothing persistent to release).
     * NOT IMPLEMENTED in this release: both slots exist for ABI stability and
     * return -ENOSYS on every chip (espm_syscall_defaults.c). Use gpio_set and
     * gpio_get, one pin at a time. */
    int (*gpio_set_mask)(uint64_t mask, uint64_t values);
    int (*gpio_get_mask)(uint64_t mask, uint64_t *out_values);

    /* Encrypted tunnel (API version 2). Keys and counters live in the firmware,
     * never in the module. One tunnel session at a time. All three return
     * -ENOSYS on a firmware that does not provide them (check before use).
     *
     * tun_begin: derive the tunnel keys from the live main session and reset
     *   both frame counters to 0. dev_nonce and srv_nonce are 16 bytes each.
     *   0 on success, negative errno on failure (e.g. no live v2 session).
     * tun_seal: seal one frame. plain = chan[2] type[1] dlen[2] || data. Writes
     *   the complete wire frame len[2, BE] || ctr[8] || ciphertext || tag[16]
     *   to out and returns its length (plain_len + 26), or a negative errno.
     *   A refusal consumes nothing: -EPROTO (no session), -EMSGSIZE (frame too
     *   large), -ENOSPC (cap too small), -EINVAL. Once the firmware has
     *   reserved a counter it is consumed even if the AEAD then fails (-EIO),
     *   and the tunnel is invalidated. Concurrent callers are safe (each gets
     *   its own counter), but a failed seal leaves a gap in the sequence, which
     *   the server treats as fatal for the tunnel: close it on any -EIO.
     * tun_open: open one received frame. in = the bytes AFTER the 2-byte len
     *   prefix (ctr[8] || ciphertext || tag[16]), in_len = that length; the
     *   firmware rebuilds the AAD. Writes the plain frame to out and returns
     *   its length. The counter must be exactly last + 1. Any failure returns a
     *   negative errno and invalidates the session: the module must close the
     *   connection and send nothing back. */
    int (*tun_begin)(const uint8_t *dev_nonce, const uint8_t *srv_nonce);
    int (*tun_seal)(const void *plain, size_t plain_len, void *out, size_t out_cap);
    int (*tun_open)(const void *in, size_t in_len, void *out, size_t out_cap);
} espm_sys_t;

/* Module entry point - every module MUST export this */
int module_entry(espm_sys_t *sys, int cmd, void *arg);

#ifdef __cplusplus
}
#endif

#endif /* ESPM_MODULE_H */
