# ESPM : Dynamic Module System

ESPM (Espilon Syscall & Payload Manager) is the dynamic code loading engine.
Modules are standard C files compiled to relocatable ELF objects and injected into IRAM at runtime.
They have **no ESP-IDF dependency** : the only interface is `espm_sys_t *`.

This page is the reference. To write and compile a module, start with [WRITING-MODULES.md](WRITING-MODULES.md).

---

## Module lifecycle

Every module exports a single entry point:

```c
int module_entry(espm_sys_t *sys, int cmd, void *arg);
```

| `cmd` | Constant | When called | Expected behaviour |
| ----- | -------- | ----------- | ------------------ |
| `0` | `ESPM_CMD_INIT` | Once, on the module's own task, after relocation | Register commands, allocate state |
| `1` | `ESPM_CMD_EXEC` | Once, right after INIT, on the same task | Daemon loop: block on `task_notify_wait`, do periodic work, feed the watchdog |
| `2` | `ESPM_CMD_STOP` | When the module is stopped (`mod_stop`, `mod_purge`), on the same task | Free state, tell background tasks to exit |

The three calls run on one FreeRTOS task, named after the module. The registry ignores the value that `module_entry` returns (with `espm.h` it is always 0).

**INIT must be short.** Do the long work in EXEC.

- The loader waits for INIT to finish before it reports the load, for at most 5 seconds. After that it logs a warning (`INIT timeout (5s)`) and carries on.
- An INIT that is still running then is not cut, and nothing waits for it any more. The load is reported, the commands that INIT registers after that point are not there yet, and INIT ends later on the module's task.
- Once the load has been reported, a stop that arrives while INIT is still running is a stop like any other (see Stopping below): a task that has not left within 500 ms is deleted inside INIT and its STOP does not run.
- Before the load has been reported, the stop is refused as busy.

After EXEC returns, the task waits for the stop request and then runs STOP. A module without `espm_exec` therefore just waits.

**EXEC pattern**: EXEC is called once and should block until the stop request arrives:

```c
void espm_exec(void)
{
    while (!task_notify_wait(5000))   /* non-zero on a notification (the stop request is one), 0 on timeout */
        watchdog_feed();
}
```

`task_notify_wait` returns as soon as the task receives a notification, so a notification sent with `task_notify_by_name` wakes it too; `should_exit()` tells whether the module is really being asked to stop.

**Watchdog.** If the module was loaded with a watchdog timeout (`espm_load_config_t.timeout_ms`; Espilon-Firmware's `mod_load` uses 30 seconds unless told otherwise):

- The module's own task must call `watchdog_feed()` at least that often for as long as the module runs, including while it waits for the stop request after EXEC returned. A module whose task stops feeding is stopped and unloaded.
- When the deadline passes, ESPM asks the task to stop first: `should_exit()` turns true and the task is notified, which makes `task_notify_wait` return.
- The task then has 200 ms to leave by itself. One that does (it polls `should_exit()` or waits in `task_notify_wait`) ends and runs its STOP. A task still running after that is deleted, and its STOP does not run.
- Only the module's own task counts: `watchdog_feed()` called from a task made with `task_create` feeds nothing.
- While the module's own task is inside a [call that cannot be interrupted](#calls-that-are-not-interrupted), its deadline is pushed out for the length of the call, and the return from the call feeds it.

**Stopping.** `mod_stop` makes `should_exit()` true at once and notifies the task, then waits up to 500 ms, looking every 10 ms, for the task to leave by itself.

- A loop such as `while (!should_exit()) { ...; delay_ms(n); }` leaves within one pass, runs STOP and is gone.
- A task that has not left after 500 ms is deleted and its STOP does not run. A module that polls more slowly than that, or never, is stopped without its STOP.
- The 500 ms is a bound that was chosen, not measured on a board. On Espilon-Firmware the stop runs on the task that reads incoming frames, so a task that never leaves holds up the link for that long.
- A stop can also be refused as busy while the module finishes a call that cannot be interrupted, and then stays pending: see [Calls that are not interrupted](#calls-that-are-not-interrupted) and [Known limitations](#known-limitations).

---

## Holding the CPU

Holding the CPU is fine when it is **bounded**. It is fatal when it is not.

Bit-banging a protocol - JTAG, SWD, 1-Wire, a tight injection loop - has to keep
the CPU across the sequence. For waits shorter than a millisecond use
`delay_us()`: it busy-waits, never yields, and is clamped to 5000 us (a longer
request is shortened, not refused). That is legitimate. A burst of tens of
microseconds, or even a few milliseconds, is nowhere near a problem. Anything
longer belongs in `delay_ms()`, which yields.

What breaks the device is an **unbounded** hold: a loop with no exit condition,
or one whose duration depends on something external that may never arrive.

```c
/* FINE - bounded, microseconds, and it has to be */
delay_us(50);                                 /* 50 us bit window */

/* FINE - waits without owning the CPU */
while (!done) { check(); delay_ms(50); }

/* WRONG - unbounded, owns the CPU until the device is reset */
while (!done) { check(); }
```

Two reasons this matters more here than in ordinary firmware. Both describe
Espilon-Firmware, the reference host.

**Command handlers do not run on your module's own task.** They run, one at a
time, on a command worker task of the host (`espm_cmdw`: 12288 bytes of stack,
priority 6), so other commands, `mod_stop` and `mod_purge` included, are still
served while a handler runs. The task that reads incoming frames (`c3po_task`)
runs at priority 7, above the worker, and both run above every task a module can
create: the main task of a module and the tasks made with `task_create` are held
to the ceiling (priority 4 by default, see [`task_create`](#task-management)), so
that a module that loops or floods the link cannot starve the channel that stops
it. A handler that is still running 15 seconds after it started is deleted and
replaced the next time a command arrives, and its module is unloaded. The host
deletes the worker through ESPM, which refuses while the handler is inside a
[call that cannot be interrupted](#calls-that-are-not-interrupted): the worker is
then left alone until the next command.

**On single-core chips** (the C3 and the C6, for instance) there is no second
core to pick up the slack.

The task watchdog of Espilon-Firmware (60 seconds, panic on timeout:
`CONFIG_ESP_TASK_WDT_TIMEOUT_S` and `CONFIG_ESP_TASK_WDT_PANIC` in its
`configs/base`) resets the device if an idle task has not run for that long.
It does **not** punish slowness - it punishes *starvation*. A blocking scan, a
socket read, an operation that takes ten minutes while yielding: all fine, the
watchdog never sees them. Only a loop that computes without ever giving the CPU
back will reach 60 seconds, and no honest bit-bang sequence comes close.

The task that reads incoming frames, `c3po_task`, is subscribed too: it feeds the
watchdog each time it comes back from a bounded wait, so a deadlock that leaves
it blocked on a lock for 60 seconds resets the device as well, and the first
lines of the next boot log name the cause (`last reset: task watchdog`).

If a module needs long work, do it in the EXEC daemon loop and return from the
command handler immediately. The handler should hand off, not compute.

> There is no critical-section primitive in the syscall table, so a bit-bang
> sequence that spins for its timing can still be preempted mid-sequence.

---

## Syscall table reference (ABI 2)

`espm_sys_t` (in `espm_module.h`) holds 192 syscall function pointers, plus the `api_version` field the firmware fills in: 193 members. The first tables give the contract of the original families. The [later additions](#later-additions) (USB device, USB raw, and the bus and signal families) follow with their exact signatures, taken from the header; the comment above each one in `espm_module.h` is its full contract and the reference.

All syscalls are function pointers in `espm_sys_t`. **Never call ESP-IDF directly from a module.** `espm.h` wraps almost every syscall in a macro, so you write `delay_ms(10)` instead of `sys->delay_ms(10)`; the ones without a macro are marked below.

Call a syscall from a task: the module's own task, a task made with `task_create`, or a command handler (it runs on a task of the host firmware). A module calls no syscall from an interrupt service routine (ISR) or any other interrupt context. Several syscalls take FreeRTOS locks or wait, which FreeRTOS does not allow there, and nothing in ESPM refuses such a call: what it does is undefined.

Some return values are negative errno codes (`-EPERM`, `-EBUSY`, `-EINVAL`, `-ENOSYS`, `-ETIMEDOUT`). They use the numbers of the toolchain's `<errno.h>`, in which `EPERM` is 1: `-EPERM` is the same value as `-1`.

### Basic

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `printf` | `int (const char *fmt, ...)` | Serial output |
| `malloc` | `void *(size_t)` | Heap alloc |
| `free` | `void (void *)` | Heap free |
| `get_free_heap` | `uint32_t (void)` | Free heap bytes |
| `get_time_us` | `int64_t (void)` | Monotonic µs clock |
| `random` | `uint32_t (void)` | 32-bit word from the hardware random number generator (`esp_random`). True random only under the conditions given under [Random](#random) |
| `delay_ms` | `void (uint32_t)` | Task sleep (yields) |
| `delay_us` | `void (uint32_t us)` | Busy-wait below a millisecond: holds the CPU, never yields, clamped to 5000 us |
| `snprintf` | `int (char *, size_t, const char *fmt, ...)` | Safe string format |

### System

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `reboot` | `void (void)` | Hard restart |
| `get_chip_info` | `int (uint32_t *model, uint32_t *cores, uint32_t *rev)` | Chip identification |

### Memory

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `caps_malloc` | `void *(size_t, uint32_t caps)` | Alloc with capability flags (e.g. `MALLOC_CAP_DMA`). **`MALLOC_CAP_EXEC` is blocked** : modules cannot self-allocate executable memory. |
| `caps_free` | `void (void *)` | Free caps-allocated memory |
| `caps_get_free` | `size_t (uint32_t caps)` | Free bytes with given caps |

### WiFi : STA

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `wifi_init_sta` | `int (void)` | Bring the radio up in station mode: initialize WiFi if it is not, set station mode if none is set, start it. Returns 0 once the radio is up, -1 if a step fails or the build has no WiFi. Call it before any scan, promiscuous or raw-frame call on a board that does not start WiFi itself (GPRS boards) |
| `wifi_deinit` | `int (void)` | Stop and deinitialize the radio (frees about 30 KB of heap). Safe when it is already down |
| `wifi_scan_start` | `int (void)` | Trigger an active 802.11 scan on all channels (blocking, about 3 to 5 s). Returns 0, or -1 if WiFi is not initialized or busy |
| `wifi_scan_get` | `int (void *results, uint16_t *count)` | Retrieve the scan results into an `espm_ap_record_t` array; `count` in: capacity, out: entries written. Returns 0 or -1 |
| `wifi_connect` | `int (const char *ssid, const char *pass)` | Connect to AP (non-blocking : poll `get_local_ip()`) |
| `wifi_disconnect` | `int (void)` | Disconnect from AP |
| `wifi_get_ap_info` | `int (uint8_t bssid[6], uint8_t *ssid, uint8_t *ch, int8_t *rssi)` | Query current AP. All pointers may be NULL. `ssid` buf ≥ 33 bytes. |
| `wifi_set_channel` | `int (uint8_t channel, uint8_t ht_mode)` | Change radio channel |
| `wifi_set_mac` | `int (const uint8_t mac[6])` | Override STA MAC address |
| `wifi_80211_tx` | `int (const void *buf, int len, bool en_sys_seq)` | Inject raw 802.11 frame |

### WiFi : SoftAP

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `ap_start` | `int (const char *ssid, const char *pass, uint8_t ch, uint8_t max_conn)` | Start a SoftAP next to the station link (APSTA mode). `ssid` up to 32 characters; `pass` 8 to 63 characters, NULL or empty = open network; `ch` 1 to 13, 0 = channel 6; `max_conn` 1 to 4. A DHCP server starts on 192.168.4.1/24. Returns 0 or -1 |
| `ap_stop` | `int (void)` | Tear down the SoftAP and return to station-only mode. Returns 0 once back in station mode, -1 (with the AP still up) if the switch fails |
| `ap_get_clients` | `int (void *buf, uint16_t *count)` | List the associated clients into an `espm_sta_record_t` array; `count` in: capacity, out: entries written. -1 if the AP is not up |

> **Output is held back across a mode switch:** for 1.5 seconds after `ap_start` or `ap_stop`, the
> `msg_*` calls return false and send nothing, because the WiFi mode switch disturbs the link to the
> operator. **Send your confirmation (`msg_info`) before calling these functions**, or wait 1.5 seconds
> before the next message.

### Promiscuous sniffer

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `promisc_start` | `int (void)` | Enable 802.11 promiscuous mode and start frame capture. Returns 0, or -1 if the receive callback or the mode is refused (nothing is captured then) |
| `promisc_stop` | `int (void)` | Disable promiscuous mode |
| `promisc_read` | `int (void *buf, int max_len)` | Read next captured DATA frame. Returns frame length or -1 if ring empty. |

Captured frames are DATA frames only. WPA2-encrypted frames appear encrypted. Ring buffer drops frames silently when full : call `promisc_read` frequently.

### NAPT

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `napt_enable` | `void (uint32_t ip_host, int enable)` | Enable/disable IPv4 NAT on the SoftAP interface. Call after `ap_start`. Requires `CONFIG_LWIP_IP_FORWARD` and `CONFIG_LWIP_IPV4_NAPT`. |

### Network : BSD sockets

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `sock_create` | `int (int domain, int type, int proto)` | Create socket |
| `sock_connect` | `int (int fd, const void *addr, uint32_t len)` | Connect |
| `sock_bind` | `int (int fd, const void *addr, uint32_t len)` | Bind (UDP servers, TCP listeners) |
| `sock_listen` | `int (int fd, int backlog)` | Mark socket as passive (TCP server) |
| `sock_accept` | `int (int fd, void *addr, uint32_t *addrlen)` | Accept incoming TCP connection. Use `sock_select` first to avoid blocking. |
| `sock_send` | `int (int fd, const void *buf, size_t len, int flags)` | Send |
| `sock_recv` | `int (int fd, void *buf, size_t len, int flags)` | Receive |
| `sock_select` | `int (int fd, int timeout_ms)` | Wait for readability (0 = poll, -1 = infinite) |
| `sock_close` | `int (int fd)` | Close socket |
| `sendto` | `int (int fd, const void *, size_t, int, const void *, uint32_t)` | UDP send |
| `recvfrom` | `int (int fd, void *, size_t, int, void *, uint32_t *)` | UDP receive |
| `setsockopt` | `int (int fd, int level, int optname, const void *, uint32_t)` | Socket options |
| `get_local_ip` | `int (uint32_t *ip, uint32_t *mask)` | Device IP + netmask (host byte order) |
| `dns_resolve` | `int (const char *host, uint32_t *ip_out)` | DNS lookup (blocking, up to ~5 s) |
| `get_arp_mac` | `int (uint32_t ip, uint8_t mac_out[6])` | ARP cache lookup |

Addresses are passed as `espm_sockaddr_t` (defined in `espm.h`), which has the layout of lwIP's `struct sockaddr_in`: `sin_len`, an 8-bit `sin_family`, `sin_port`, `sin_addr`, `sin_zero`. Set the members by name. A positional initializer such as `{ AF_INET, htons(p), ip }` compiles but fills the wrong members.

```c
espm_sockaddr_t a = { 0 };
a.sin_len    = sizeof(a);
a.sin_family = AF_INET;
a.sin_port   = htons(80);
a.sin_addr   = htonl(ESPM_IP(192, 168, 1, 1));
sock_connect(fd, &a, sizeof(a));
```

### ARP injection

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `arp_send` | `int (uint8_t op, const uint8_t *smac, uint32_t sip, const uint8_t *dmac, uint32_t dip)` | Inject raw ARP frame on WiFi STA |

`op`: 1 = REQUEST, 2 = REPLY. `smac = NULL` → use device MAC. IPs in host byte order.

### BLE

Requires `CONFIG_BT_NIMBLE_ENABLED`. BLE is not initialized at boot: call `ble_controller_init()` before any other BLE syscall.

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `ble_controller_init` | `int (void)` | Initialize NimBLE host + BT controller. Idempotent. Call once before any BLE operation. |
| `ble_controller_deinit` | `void (void)` | Release BLE stack. |
| `ble_scan` | `int (uint32_t duration_ms, void *results, uint16_t *count)` | Passive scan into an `espm_ble_device_t` array (`count` in: capacity, out: devices written), one entry per address with the strongest RSSI. Blocking for `duration_ms` plus up to 1.5 s: call it from a background task, not from a command handler. Returns 0; `-ETIMEDOUT` if the stack never reported the end of the scan (the discovery is cancelled and `*count` is 0); -1 if BLE is not available. |
| `ble_adv_start` | `int (const uint8_t *data, uint8_t len, uint16_t itvl_ms, const uint8_t *addr)` | Start non-connectable advertising. `addr = NULL` uses random address. |
| `ble_adv_stop` | `int (void)` | Stop advertising. |
| `ble_connect` | `int (const uint8_t addr[6], uint8_t addr_type, uint32_t timeout_ms)` | Connect to peripheral. Returns connection handle or -1. |
| `ble_disconnect` | `int (uint16_t conn_handle)` | Disconnect. |
| `ble_gatt_discover` | `int (uint16_t conn_handle, void *services, uint16_t *count)` | Discover the primary services into an `espm_ble_service_t` array (`count` in: capacity, out: entries written). |
| `ble_gatt_chars` | `int (uint16_t conn_handle, uint16_t start_handle, uint16_t end_handle, void *chars, uint16_t *count)` | Discover the characteristics of one service into an `espm_ble_char_t` array. |
| `ble_gatt_read` | `int (uint16_t conn_handle, uint16_t val_handle, void *buf, size_t *len)` | Read a characteristic value. `*len` in: buffer capacity, out: bytes written. |
| `ble_gatt_write` | `int (uint16_t conn_handle, uint16_t val_handle, const void *data, size_t len)` | Write a characteristic value (without response if the characteristic has property 0x04, otherwise with response). |
| `ble_gatt_subscribe` | `int (uint16_t conn_handle, uint16_t cccd_handle, uint8_t notify, uint8_t indicate)` | Enable notifications or indications through the characteristic's CCCD handle (usually `val_handle + 1`, but enumerate rather than assume). Both zero unsubscribes. |
| `ble_gatt_notify_poll` | `int (uint16_t *val_handle, void *buf, size_t *len, uint32_t timeout_ms)` | Fetch the next received notification: `*val_handle` is the characteristic it came from, `*len` in: capacity, out: bytes written. Returns 0, or -1 if none arrived within the timeout. The buffer holds 4 notifications; beyond that the oldest are lost. |
| `ble_gatt_set_timeout` | `int (uint32_t ms)` | Set the timeout of the GATT operations; 0 restores the default of 10 s. |
| `ble_set_addr` | `int (const uint8_t addr[6])` | Override the BLE address with a static random one (the top 2 bits of `addr[5]` set); NULL generates a fresh random address. Takes effect for the next advertising or connection. |

The GATT operations return 0 on success and otherwise the target's ATT error code, negated: `-0x02` read not permitted, `-0x03` write not permitted, `-0x05` insufficient authentication, `-0x0D` invalid attribute value length, and so on. `-1` is the generic code when the failure is local (invalid argument, table busy, timeout) and no ATT response was received. That code is the most useful thing an unknown device returns: it says whether a write was understood, refused or malformed.

> **Availability:** BLE is built into Espilon-Firmware's esp32c3, esp32c6 and esp32s3 images (the `-ble` release sets), and not into the classic ESP32 or ESP32-S3 rev v0.2 ones. On a build without BLE the `ble_*` syscalls refuse with an error. BLE is not started at boot: call `ble_controller_init()` (idempotent) first, and `ble_controller_deinit()` when you are done, which frees about 130 KB of RAM.

### Crypto

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `sha256` | `int (const void *in, size_t len, void *out)` | SHA-256 (32-byte output) |
| `hmac_sha256` | `int (const void *key, size_t klen, const void *data, size_t dlen, void *out)` | HMAC-SHA256 (32-byte output) |
| `chacha20` | `int (const uint8_t key[32], const uint8_t nonce[12], uint32_t counter, const void *in, size_t len, void *out)` | ChaCha20 stream cipher. `out` may equal `in`. No auth tag : combine with `hmac_sha256`. |
| `crypto_encrypt` | `int (const void *plain, size_t len, void *out, size_t out_cap)` | ChaCha20-Poly1305 AEAD encrypt using the device's session key. Output: `nonce[12] \|\| ct \|\| tag[16]`. `out_cap` ≥ `len + 28`. |
| `crypto_decrypt` | `int (const void *in, size_t in_len, void *out, size_t out_cap)` | Decrypt + verify session AEAD frame. Returns plaintext length or -1 on auth failure. |

### Hardware (direct MMIO)

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `hw_trng` | `uint32_t (void)` | Raw read of the hardware random generator's register. Same conditions as `random`: see [Random](#random) |
| `hw_mac_raw` | `uint64_t (void)` | Fused MAC address |
| `hw_secure_boot` | `bool (void)` | Secure Boot enabled? |
| `hw_jtag_disabled` | `bool (void)` | JTAG disabled in eFuse? |
| `hw_aes_block` | `void (const uint8_t *key, const uint8_t *in, uint8_t *out)` | AES-128 hardware block |
| `hw_sha256` | `void (const uint8_t *data, size_t len, uint8_t *out)` | SHA-256 hardware accelerator |

### GPIO

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `gpio_set_dir` | `int (int pin, int mode)` | Set direction (0 = input, 1 = output) |
| `gpio_set` | `int (int pin, int level)` | Set output level |
| `gpio_get` | `int (int pin)` | Read input level |

> **GPIO restrictions:** pins wired to the SPI flash / PSRAM bus, and pins that do not exist on the
> SoC, are blocked: `gpio_set_dir`, `gpio_set`, `gpio_get`, `uart_init` and `i2c_init` return `-EPERM`
> for them. `gpio_set_dir` and `gpio_set` return `-EINVAL` for an output on an input-only pad
> (ESP32 GPIO34 to 39, ESP32-S2 GPIO46), which stay legal as inputs.
> The table is per target (source of truth: `src/espm_hwguard.h`):
>
> | Target | Refused |
> | ------ | ------- |
> | ESP32 | 6-11 (flash); 24, 28-31 (not bonded out); 16, 17 when `CONFIG_SPIRAM` |
> | ESP32-S3 / S2 | 22-32 (22-25 absent, 26-32 flash/PSRAM); 33-37 with octal PSRAM or flash |
> | ESP32-C3 | 11 (VDD_SPI), 12-17 (flash) |
> | ESP32-C6 | 24-30 (flash) |
>
> USB-Serial-JTAG pins are deliberately not blocked (driving them drops the USB console, it does not
> damage the chip).

### Task management

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `task_create` | `int (void (*fn)(void *), const char *name, uint32_t stack_bytes, void *arg, int priority)` | Spawn a FreeRTOS task for the module. `stack_bytes` is in BYTES on every chip, at most **8192**. `priority` is lowered, never refused, to the board's ceiling (see below). Returns 0, or -1 when no task was created (the cases are listed below the table). |
| `task_exit` | `void (void)` | **Must** be called at the end of every task spawned via `task_create`. |
| `task_notify_wait` | `int (uint32_t timeout_ms)` | Block up to `timeout_ms`. Returns non-zero when the task received a notification (the stop request is one; `task_notify_by_name` sends another), 0 on timeout. Use it in the EXEC daemon loop. |
| `task_notify_by_name` | `int (const char *task_name, uint32_t value)` | Send a notification to a named task. Returns 0, or -1 if no task has that name. |
| `get_tick_count` | `uint32_t (void)` | FreeRTOS tick count |
| `watchdog_feed` | `void (void)` | Feed the module's watchdog. Only the module's own task counts: from a task made with `task_create` it feeds nothing. Call it at least once per timeout, in the EXEC loop. |
| `should_exit` | `bool (void)` | Has this module been asked to stop? Poll it in every long-running loop, background tasks above all. A loop that never polls it does not crash the device and is not cut: it runs to its natural end, the module is listed ORPHANED (a transient state) until then, and it is freed when the last context leaves it. A loop that never ends keeps the memory and the registry slot taken until the board restarts. |

`task_create` rules:

- The priority ceiling is `CONFIG_ESPM_MODULE_TASK_PRIO_MAX` (4 unless the integrator changed it): a request for 6 runs at 4, a request for 2 runs at 2. The ceiling is always below 8, the priority of the ESPM watchdog, and the main task of the module is held to the same one.
- It returns -1 when the stack is above the limit.
- It returns -1 when the priority is negative.
- It returns -1 when the task cannot be created.
- It returns -1 when the registry cannot follow the task: the caller belongs to no loaded module, its module is being stopped, or 16 child tasks are already alive.
- The limit of 16 is shared by every loaded module, not granted to each. A child gives its place back when it calls `task_exit`, so a module that spawns tasks repeatedly must check the return value.

A background task made with `task_create` is also ended when its module is being stopped: `delay_ms`, `task_notify_wait` and `watchdog_feed` do not return to it, so a plain `while (1) { work(); delay_ms(10); }` loop is unwound without polling `should_exit()`. Poll it yourself if the task has resources to release before it ends.

### Management Protocol responses

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `msg_info` | `bool (const char *tag, const char *msg, const char *request_id)` | Send INFO line (progress, human-readable output) |
| `msg_result` | `bool (const char *tag, const char *msg, const char *request_id)` | **Signal command completion.** C3PO stops waiting. Call at the end of every command handler. |
| `msg_error` | `bool (const char *tag, const char *msg, const char *request_id)` | Send ERROR line. Always follow with `msg_result`. |
| `msg_data` | `bool (const char *tag, const void *data, size_t len, bool eof, const char *request_id)` | Send binary or structured data. `eof=true` on last chunk. |

All return `false`, and send nothing, if the operator channel is not connected, and for 1.5 seconds after `ap_start` or `ap_stop`.

> Background commands must call `msg_result` from their background task when done, not from the command handler itself.

### Command registration

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `cmd_register` | `int (const char *name, espm_cmd_handler_t handler, void *module_ctx)` | Publish a named command, from INIT. `name` is at most 31 characters. `handler` runs when the operator sends the command, with `ctx->args` (the rest of the line, may be empty), `ctx->request_id` (may be NULL) and `ctx->module_ctx` (your `module_ctx`); the context lives on the caller's stack, do not keep a pointer to it. Returns 0, or -1 if the registry is full or the name is taken |
| `cmd_unregister` | `void (const char *name)` | Remove a command (called automatically on `mod_stop`) |

### Logging

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `log_write` | `void (int level, const char *tag, const char *fmt, ...)` | ESP_LOG-style serial output |

### Sync primitives

FreeRTOS mutex and queue exposed to modules. Use when a module spawns multiple tasks.

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `mutex_create` | `void *(void)` | Create mutex. Returns handle or NULL. |
| `mutex_take` | `int (void *handle, uint32_t timeout_ms)` | Acquire. Returns 1 acquired, 0 timeout. |
| `mutex_give` | `void (void *handle)` | Release (from the task that took it). |
| `mutex_delete` | `void (void *handle)` | Destroy. Never call while held. |
| `queue_create` | `void *(uint32_t len, uint32_t item_size)` | Create queue. Returns NULL on failure. |
| `queue_send` | `int (void *handle, const void *item, uint32_t timeout_ms)` | Push. Returns 0 / -1. |
| `queue_recv` | `int (void *handle, void *item, uint32_t timeout_ms)` | Pop. Returns 0 / -1. |
| `queue_delete` | `void (void *handle)` | Destroy queue. |

### Random

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `random_bytes` | `void (void *buf, size_t len)` | Fill with `len` bytes from the same generator as `random` (one `esp_random` word per four bytes). Same conditions. |

`random` and `random_bytes` return what ESP-IDF's `esp_random` returns. ESP-IDF documents that output as true random while WiFi or Bluetooth is enabled, and points to other prerequisites otherwise (see "Random Number Generation" in the ESP-IDF Programming Guide). On a board that runs neither, a GPRS board for example, the quality is not guaranteed: do not make a key or a nonce from it there without checking those prerequisites. `hw_trng` reads the generator's register directly, and the same conditions apply.

### Module-private NVS storage

The NVS namespace is the name of the module that owns the calling task: the name the registry holds for the module, 15 characters at most. You do not set it, and the name of the calling task plays no part.

A module owns these tasks:

- its own task (`espm_init`, `espm_exec` and `espm_stop` run on it);
- the tasks it made with `task_create`, at any depth;
- the task the host runs one of its command handlers on.

The consequences:

- A module finds the same values from `espm_init`, from a command handler and from a task of its own.
- It finds them again after it is unloaded and loaded back, or after the board restarts.
- Two modules never share a namespace.
- A call from a task that belongs to no module (a task of the firmware itself) returns -1 and opens nothing.
- Keys are plain strings of at most 15 characters; `len` must be above 0.

What this is not: a way to keep one module's data from another, since a module is native code in the firmware's address space. Only the default NVS partition is reached. The values are lost when that partition is erased: `erase_flash` does it, and Espilon-Firmware does it itself at boot when NVS reports no free page or a new format version. Renaming a module leaves its values behind under the old name. A module named `espm` or `espilon-cfg` reads and writes the namespace of that name, which ESPM's persistence and Espilon-Firmware's runtime configuration use: give a module another name.

The three calls hold the NVS lock, which belongs to the whole firmware, for the length of the call, so they run as [calls that cannot be interrupted](#calls-that-are-not-interrupted). A module that has been taken down gets -1 from them.

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `nvs_set` | `int (const char *key, const void *data, size_t len)` | Write blob. Returns 0, or -1 on failure (flash full, NVS error, no calling module, module taken down). |
| `nvs_get` | `int (const char *key, void *buf, size_t *len)` | Read blob. `*len` in: capacity; out: bytes read. Returns 0, or -1 if the key is not found, `buf` is too small, there is no calling module or the module has been taken down. |
| `nvs_del` | `int (const char *key)` | Delete key. Returns 0, or -1 if the key is not found, there is no calling module or the module has been taken down. |

### UART

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `uart_init` | `int (int port, uint32_t baud, int tx_pin, int rx_pin)` | Configure UART. `-1` for pins = keep current. Safe to call again from the same module. Returns 0, `-EPERM` (forbidden pin, or caller not attributable to a module), `-EBUSY` (port held by another module), `-EINVAL` (bad port), or -1 (driver error). |
| `uart_write` | `int (int port, const void *data, size_t len)` | Send bytes (blocking). Returns bytes written or -1. |
| `uart_read` | `int (int port, void *buf, size_t len, uint32_t timeout_ms)` | Read bytes. Returns bytes read (0 on timeout) or -1. |

### I2C

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `i2c_init` | `int (int port, int sda_pin, int scl_pin, uint32_t freq_hz)` | Configure I2C master. `freq_hz` typically 100000 or 400000. Same return codes as `uart_init`. |
| `i2c_write` | `int (int port, uint8_t addr, const void *data, size_t len)` | Write to 7-bit device. Returns 0 on ACK, -1 on NACK. |
| `i2c_read` | `int (int port, uint8_t addr, void *buf, size_t len)` | Read from device. Returns bytes read or -1. |

### Utilities

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `icmp_ping` | `int (uint32_t ip_host, uint32_t timeout_ms)` | ICMP echo. Returns RTT ms (min 1) or -1 on timeout. `ip_host` in host byte order. |

### String and memory helpers

Use these instead of declaring libc functions `extern`: going through the table keeps a module's references to the firmware inside the list of syscalls.

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `strlen` | `size_t (const char *s)` | String length |
| `strcmp` | `int (const char *a, const char *b)` | Compare two strings |
| `strncmp` | `int (const char *a, const char *b, size_t n)` | Compare at most `n` characters |
| `memcpy` | `void *(void *dst, const void *src, size_t n)` | Copy memory |
| `memset` | `void *(void *dst, int c, size_t n)` | Fill memory |
| `memcmp` | `int (const void *a, const void *b, size_t n)` | Compare memory |

Every length comes from the module and is used as is by the libc call underneath, exactly as if the module called libc directly.

### Encoding

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `hex_encode` | `int (const uint8_t *in, size_t in_len, char *out, size_t out_size)` | Lowercase hex. Honours `out_size` (it truncates rather than overflows) and returns the number of characters written, without the NUL, or -1 if the buffer cannot hold even one |
| `base64_encode` | `int (const uint8_t *in, size_t in_len, char *out, size_t out_size)` | Base64, same rules |

### Modem (GPRS builds)

Only on builds with `CONFIG_NETWORK_GPRS`; elsewhere they return -1. Each puts a buffer of `CONFIG_ESP_MODEM_C_API_STR_MAX` bytes (128 by default) on the caller's stack, and `modem_sms_send` another 162 bytes. The build stops with an error when that option is above 256: at 256, `modem_sms_send` holds 418 bytes of the 4096 that a module's task has by default. All three, like `nvs_set`, `nvs_get` and `nvs_del`, run as [calls that cannot be interrupted](#calls-that-are-not-interrupted).

| Syscall | Signature | Description |
| ------- | --------- | ----------- |
| `modem_at` | `int (const char *cmd, char *resp, size_t resp_len, uint32_t timeout_ms)` | Send a raw AT command. `resp` (not NULL) and `resp_len` (not 0) describe the answer buffer: the answer is cut to `resp_len - 1` bytes and always ends with a NUL, and the rest of `resp` is zeroed. `timeout_ms` is at most 120000: a larger value is refused, not cut. Returns 0, or -1 (cases below the table). |
| `modem_signal` | `int (int *rssi_out, char *oper_out)` | Signal quality and operator name. Either pointer may be NULL; `oper_out` needs 32 bytes. Takes up to 3 s for the signal and up to 5 s for the operator name. Returns 0, or -1 if the modem is not available or the module has been taken down |
| `modem_sms_send` | `int (const char *number, const char *message)` | Send an SMS in text mode. Returns 0 when the modem answers OK to the text, which is acceptance by the modem and not delivery; -1 otherwise (rules below the table). |

`modem_at` returns -1 when:

- the modem is not available;
- an argument is invalid (a `timeout_ms` above 120000 included, and then nothing is sent);
- the module has been taken down;
- the command failed or timed out (`resp` then holds what the modem sent, if anything).

`modem_signal` returns -1 when the modem is not available or the module has been taken down.

`modem_sms_send` rules:

- `number`: international format, an optional `+` then digits and nothing else, 1 to 20 characters in all.
- `message`: at most 160 bytes (a multi-byte character counts for all of its bytes), holding no Ctrl-Z (0x1A) and no ESC (0x1B), which the modem reads as the end of the text and as its cancellation.
- 160 bytes is not 160 septets: in the GSM 7-bit alphabet braces, brackets, tilde, backslash, vertical bar and caret take two, and the modem refuses such a text once it has been sent the text mode and the destination.
- It returns -1 if the modem is unavailable or refuses text mode, if the number or the text breaks those rules (then nothing is sent, and nothing is cut or removed), or if the module has been taken down.
- The call can block for about 127 s (2 s for the text mode, 5 s for the prompt, up to 120 s for the network's answer; read from the sources of the modem driver, not measured on a board). A watchdog timeout above 127000 ms is therefore not needed: see [Calls that are not interrupted](#calls-that-are-not-interrupted).

### Calls that are not interrupted

`modem_at`, `modem_signal`, `modem_sms_send`, `nvs_set`, `nvs_get` and `nvs_del` hold a lock that belongs to the whole firmware for the length of the call: the modem's command lock, the NVS lock. A task deleted inside one would leave that lock taken for good, and every later modem or NVS call of every module would wait for it. So, while a task of a module is inside one of these calls, for at most 300 seconds:

- `mod_stop` is refused as busy (`ESPM_ERR_BUSY`) and carries nothing out, but the request is kept.
  - When the module's own task leaves the call, it goes back into module code with `should_exit()` true and a notification pending. A module that polls runs its STOP and leaves.
  - If it has not left after `ESPM_STOP_WAIT_MS`, the registry asks again (notification, 500 ms wait, forced delete, free): the normal stop.
  - A task that never polls and is back in a call by then ends at the next call it leaves.
  - The caller does not need to ask again, but may: it gets BUSY while the module goes down and NOT_FOUND once it is gone.
- the module's watchdog does not expire: the deadline of the module's own task is pushed out for the length of the call, and the return from the call feeds it;
- the host's recycling of its command worker is refused while that worker runs a handler of the module, and a fault of another task of the module does not delete this one;
- the module is not freed under the task.

A module that has been taken down meanwhile (by a fault of one of its other tasks, for one) is dying. Its task ends when the call returns instead of going back into module code, and the module is freed then. A module that has been taken down gets -1 from these six calls, and the call is not made.

The 300 seconds count from the moment the task enters the call.

- For the modem they include the wait for the modem's command lock behind other modem commands (a module's, or the firmware's own GPRS code): a call that waited W seconds is protected for 300 minus W seconds.
- Past 300 seconds the protection ends, because a task stuck that long in a driver has lost its lock whatever is done: a stop or a kill that asks then deletes the task.
- `modem_at` refuses a `timeout_ms` above 120000 (`ESPM_MODEM_TIMEOUT_MAX_MS`: -1, nothing is sent), so that a wait always fits in the bound.
- The other calls (messages, sockets, the console) carry no such promise.

### Later additions

These syscalls were appended after `api_version` or sit at the very end of the table. The signatures below are generated from `espm_module.h`; the comment above each one in the header is its contract. The USB raw group and the bus and signal families have no macro in `espm.h`, except the three tunnel slots: call the others as `sys->name(...)`.

#### USB device (ESP32-S3 only)

Only the ESP32-S3 has USB-OTG; `usb_dev_config` returns `USB_ERR_NO_HARDWARE` on the other chips. One module owns the USB device at a time: a second `usb_dev_config` gets `USB_ERR_ALREADY`. The host firmware owns the USB driver and fills these slots; until it does, each answers `-ENOSYS`.

Error codes: `USB_OK` 0, `USB_ERR_ALREADY` -1, `USB_ERR_NOT_CONFIGURED` -2, `USB_ERR_PARAM` -3, `USB_ERR_NOMEM` -4, `USB_ERR_NO_HARDWARE` -5, `USB_ERR_NOT_READY` -6, `USB_ERR_TIMEOUT` -7, `USB_ERR_BUSY` -8.

- `USB_ERR_BUSY` means the resource is momentarily unavailable and the call did nothing, so call again later.
- `usb_hid_send` returns it when the HID endpoint is full or not ready (nothing was queued). No other USB call returns it, `usb_raw_mode` included.
- It is a USB code, not the errno `-EBUSY` of the bus calls.

| Syscall | Signature |
| ------- | --------- |
| `usb_dev_config` | `int (const espm_usb_desc_t *desc, uint32_t classes)` |
| `usb_dev_start` | `int (void)` |
| `usb_dev_stop` | `int (void)` |
| `usb_dev_mounted` | `int (void)` |
| `usb_dev_poll_event` | `int (espm_usb_evt_t *out, uint32_t timeout_ms)` |
| `usb_hid_add` | `int (const espm_usb_hid_report_desc_t *report_desc)` |
| `usb_hid_ready` | `int (void)` |
| `usb_hid_send` | `int (uint8_t report_id, const void *data, size_t len)` |
| `usb_hid_poll_output` | `int (uint8_t *rid, void *buf, size_t max, uint32_t timeout_ms)` |
| `usb_msc_add` | `int (uint32_t block_count, uint16_t block_size)` |
| `usb_msc_set_block` | `int (uint32_t lba, const void *data, uint16_t len)` |
| `usb_msc_get_pending_read` | `int (uint32_t *out_lba_list, uint16_t *out_count, uint16_t max_count)` |
| `usb_msc_wait_block_ready` | `int (uint32_t timeout_ms)` |
| `usb_cdc_add` | `int (void)` |
| `usb_cdc_write` | `int (const void *data, size_t len)` |
| `usb_cdc_read` | `int (void *buf, size_t max, uint32_t timeout_ms)` |
| `usb_net_add` | `int (const uint8_t mac[6])` |
| `usb_net_rx` | `int (void *frame, size_t max, uint32_t timeout_ms)` |
| `usb_net_tx` | `int (const void *frame, size_t len)` |
| `usb_query_liveness` | `int (espm_usb_liveness_t *out)` |

#### USB raw (ESP32-S3 only, no macro)

Fully declarative: the module hands descriptors and responses to the firmware as data, and the firmware applies them inside the USB task; no module code runs there. The module observes with `usb_raw_poll_setup` and declares again. Until the host firmware installs its engine, these nine slots answer `USB_ERR_NOT_READY`. Set the raw mode with `usb_raw_mode` BEFORE `usb_dev_start()`: once the USB stack is installed, `usb_raw_mode` returns `USB_ERR_ALREADY` and the mode is unchanged.

| Syscall | Signature |
| ------- | --------- |
| `usb_raw_set_descriptors` | `int (const uint8_t *device_desc, size_t device_desc_len, const uint8_t *config_desc, size_t config_desc_len, const uint8_t **string_descs, const size_t *string_lens, uint16_t string_count)` |
| `usb_raw_declare_control` | `int (const espm_usb_setup_match_t *match, const espm_usb_control_response_t *resp)` |
| `usb_raw_declare_default` | `int (const espm_usb_control_response_t *resp)` |
| `usb_raw_endpoint_write` | `int (uint8_t ep_addr, const void *data, size_t len)` |
| `usb_raw_endpoint_read` | `int (uint8_t ep_addr, void *buf, size_t max, uint32_t timeout_ms)` |
| `usb_raw_poll_setup` | `int (espm_usb_setup_t *out, uint32_t timeout_ms)` |
| `usb_raw_mode` | `int (int enable)` |
| `usb_raw_enum_reset` | `int (void)` |
| `usb_class_declare_malformation` | `int (uint32_t class_id, const espm_usb_malform_spec_t *spec)` |

#### Bus and signal families (no macro, except the tunnel slots)

These 43 slots sit at the end of the table. ESPM implements the 38 bus and signal slots behind the same pin and bus guards as the original families. `gpio_set_mask` and `gpio_get_mask` are not implemented, and the three tunnel slots are supplied by the host firmware (see the notes below). A slot that nobody wired answers `-ENOSYS`.

| Syscall | Signature | Family |
| ------- | --------- | ------ |
| `spi_init` | `int (int host, int mosi_pin, int miso_pin, int sclk_pin, uint32_t clock_hz, uint8_t mode)` | SPI master |
| `spi_transfer` | `int (int host, int cs_pin, const void *tx, void *rx, size_t len, uint32_t timeout_ms)` | SPI master |
| `uart_write_timeout` | `int (int port, const void *data, size_t len, uint32_t timeout_ms)` | UART |
| `i2c_xfer` | `int (int port, uint8_t addr, const void *wbuf, size_t wlen, void *rbuf, size_t rlen, uint32_t timeout_ms)` | I2C combined transfer |
| `adc_init` | `int (int unit, int channel, int atten)` | ADC |
| `adc_read_raw` | `int (int unit, int channel)` | ADC |
| `adc_read_mv` | `int (int unit, int channel)` | ADC |
| `twai_init` | `int (int controller, int tx_pin, int rx_pin, uint32_t bitrate_bps)` | TWAI (CAN) |
| `twai_send` | `int (int controller, uint32_t id, const void *data, size_t len, bool extended, bool rtr, uint32_t timeout_ms)` | TWAI (CAN) |
| `twai_recv` | `int (int controller, uint32_t *out_id, void *out_data, size_t *out_len, bool *out_extended, bool *out_rtr, uint32_t timeout_ms)` | TWAI (CAN) |
| `twai_get_status` | `int (int controller, int *out_state, uint32_t *out_tx_err_count, uint32_t *out_rx_err_count)` | TWAI (CAN) |
| `twai_recover` | `int (int controller)` | TWAI (CAN) |
| `rmt_tx_init` | `int (int channel, int gpio_pin, uint32_t resolution_hz)` | RMT |
| `rmt_tx_symbols` | `int (int channel, const espm_rmt_symbol_t *symbols, size_t count, uint32_t timeout_ms)` | RMT |
| `rmt_rx_init` | `int (int channel, int gpio_pin, uint32_t resolution_hz, uint32_t min_ns, uint32_t max_ns)` | RMT |
| `rmt_rx_symbols` | `int (int channel, espm_rmt_symbol_t *out_symbols, size_t *inout_count, uint32_t timeout_ms)` | RMT |
| `onewire_init` | `int (int line, int gpio_pin)` | 1-Wire (rides on two RMT channels) |
| `onewire_reset` | `int (int line)` | 1-Wire |
| `onewire_write_byte` | `int (int line, uint8_t byte)` | 1-Wire |
| `onewire_read_byte` | `int (int line)` | 1-Wire |
| `onewire_search_rom` | `int (int line, uint8_t *out_roms, size_t max_roms)` | 1-Wire |
| `i2c_slave_init` | `int (int port, uint8_t addr7, int sda_pin, int scl_pin)` | I2C slave |
| `i2c_slave_set_response` | `int (int port, const void *data, size_t len)` | I2C slave |
| `i2c_slave_poll_write` | `int (int port, void *buf, size_t max, uint32_t timeout_ms)` | I2C slave |
| `spi_slave_init` | `int (int host, int mosi_pin, int miso_pin, int sclk_pin, int cs_pin, uint8_t mode)` | SPI slave |
| `spi_slave_arm` | `int (int host, const void *tx, size_t tx_len, size_t rx_capacity)` | SPI slave |
| `spi_slave_poll_result` | `int (int host, void *rx_buf, size_t rx_max, size_t *out_len, uint32_t timeout_ms)` | SPI slave |
| `uart_init_ex` | `int (int port, uint32_t baud, int tx_pin, int rx_pin, uint8_t data_bits, uint8_t parity, uint8_t stop_bits)` | UART framing |
| `uart_send_break` | `int (int port, const void *data, size_t len, int break_bits)` | UART framing |
| `uart_poll_event` | `int (int port, uint8_t *evt_type, uint32_t timeout_ms)` | UART framing |
| `dac_init` | `int (int channel)` | DAC |
| `dac_write` | `int (int channel, uint8_t value)` | DAC |
| `pwm_init` | `int (int channel, int pin, uint32_t freq_hz, uint8_t resolution_bits)` | PWM (LEDC) |
| `pwm_set_duty` | `int (int channel, uint32_t duty)` | PWM (LEDC) |
| `pwm_stop` | `int (int channel, int idle_level)` | PWM (LEDC) |
| `pcnt_init` | `int (int unit, int pin_a, int pin_b, int mode)` | Pulse counter |
| `pcnt_get_count` | `int (int unit, int16_t *out_count)` | Pulse counter |
| `pcnt_clear` | `int (int unit)` | Pulse counter |
| `gpio_set_mask` | `int (uint64_t mask, uint64_t values)` | GPIO group, not implemented |
| `gpio_get_mask` | `int (uint64_t mask, uint64_t *out_values)` | GPIO group, not implemented |
| `tun_begin` | `int (const uint8_t *dev_nonce, const uint8_t *srv_nonce)` | Tunnel seal (API 2) |
| `tun_seal` | `int (const void *plain, size_t plain_len, void *out, size_t out_cap)` | Tunnel seal (API 2) |
| `tun_open` | `int (const void *in, size_t in_len, void *out, size_t out_cap)` | Tunnel seal (API 2) |

Notes taken from the header comments:

- `tun_begin`, `tun_seal` and `tun_open` (API 2) have macros in `espm.h`. ESPM does not implement them: the host firmware supplies them through the weak hooks `espm_fw_tun_begin`, `espm_fw_tun_seal` and `espm_fw_tun_open`, and the slots answer `-ENOSYS` where it does not.
- `gpio_set_mask` and `gpio_get_mask` exist for ABI stability and return `-ENOSYS` on every chip. Use `gpio_set` and `gpio_get`, one pin at a time.
- The I2C slave rides on the legacy ESP-IDF I2C driver, which gives no completeness guarantee. When the 256-byte receive ring is full the newest bytes are dropped with no error and no counter (call `i2c_slave_poll_write` every 10 to 50 ms); `poll_write` does not say where a master write ends; what a master reads after the queued response runs out is unspecified; `i2c_slave_set_response` appends to a 256-byte transmit ring with no flush. It was checked against a model of the driver, not on silicon.
- The SPI slave handles one transaction at a time, with no queue: `spi_slave_arm`, then `spi_slave_poll_result` (`-ETIMEDOUT` keeps it armed; call again). The hardware CS is mandatory. A port open as master answers `-ENOTSUP` to the slave calls, and the other way round.
- `uart_init_ex` opens the port with an event queue, which `uart_poll_event` needs; a port opened with `uart_init` answers `-ENOTSUP`, and the two inits do not mix (`-EBUSY`). Events are coalesced sticky bits, not a counter: `ESPM_UART_EVT_BREAK`, `_PARITY_ERR`, `_FRAME_ERR`, `_OVERFLOW`.
- An `espm_rmt_symbol_t` is 8 bytes (durations in ticks, fixed when the channel is initialized); at most `ESPM_RMT_MAX_SYMBOLS` (256) per call.

### Error codes

`espm_err_t` (in `espm_types.h`) is what `espm_registry_load`, `espm_registry_unload`, `espm_load`, the persistence calls and the two recycling calls of the [integration guide](INTEGRATION.md#recycling-a-stuck-task) return:

| Code | Value | Meaning |
| ---- | ----- | ------- |
| `ESPM_OK` | 0 | Success |
| `ESPM_ERR_INVALID` | -1 | Bad argument, or a module the validator refuses (malformed ELF, a section or table outside its limits). It is also what `espm_verify_blob` returns when the verifier holds no key |
| `ESPM_ERR_SIGNATURE` | -2 | The blob did not verify. `espm_registry_load` reports every refusal by the verifier this way, including one that holds no key (before `espm_verify_init`, after `espm_verify_deinit`) |
| `ESPM_ERR_ALLOC` | -3 | Allocation failed |
| `ESPM_ERR_RELOC` | -4 | Relocation failed, or build flags the loader cannot accept (for example a non-empty Xtensa `.literal` section) |
| `ESPM_ERR_SYMBOL` | -5 | Unresolved symbol |
| `ESPM_ERR_REGISTRY` | -6 | Registry or watchdog table full |
| `ESPM_ERR_TIMEOUT` | -7 | Timeout |
| `ESPM_ERR_DECOMPRESS` | -8 | Reserved: no ESPM function returns it in 1.0 |
| `ESPM_ERR_NET` | -9 | Network error |
| `ESPM_ERR_PERSIST` | -10 | Persistence store error |
| `ESPM_ERR_NOT_FOUND` | -11 | Not found |
| `ESPM_ERR_STORE` | -12 | Store error (the experimental store) |
| `ESPM_ERR_BUSY` | -13 | Nothing was done and the call can be made again later. `espm_registry_unload` returns it for a module that `mod_load` has not finished with, for a module whose main task is inside a [call that cannot be interrupted](#calls-that-are-not-interrupted) (the request is kept and the stop is carried out when the task leaves the call), and for a stop under way that has not finished within `ESPM_TEARDOWN_WAIT_MS` (it completes by itself); `espm_registry_recycle_borrower` and `espm_registry_delete_host_task` return it for a task inside such a call |

---

## Known limitations

These limits are known and are not fixed in 1.0.0. They are listed so that a module author or an integrator does not find them by surprise.

### For module authors

- **A fault during a forced stop.** On a chip with two cores, a task of a module that faults at the very instant a forced stop deletes it can make the board restart. This has not been observed.
- **A handler that never polls `should_exit()` runs to its end.** Once a stop is under way, `mod_stop` and `espm_registry_unload` answer OK only when the module has left the registry. A command handler that does not poll `should_exit()` is not cut: the call waits up to `ESPM_TEARDOWN_WAIT_MS`, answers `ESPM_ERR_BUSY` if the module is still there, and the last context out frees it when the handler ends (the module is listed ORPHANED until then). A handler that never ends keeps its memory and its slot until the board restarts.
- **A call that never returns.** A module stopped during a modem or NVS call that never returns stays loaded, and listed, while the call lasts: the stop stays pending and `mod_stop` answers BUSY, until 300 seconds have passed since the call began. Then a module loaded with a watchdog is killed by it; a module loaded without one stays until a new `mod_stop` arrives.
- **Several modules on one modem.** Modules that send long modem commands at the same time can outlast the 300 second protection, because the wait for the modem's command lock counts toward it. The modem can then stop answering until the board restarts.
- **A late INIT can end the wait of the next load.** If a module is taken down while its `espm_init` is running, and that INIT still reaches its end, it can wake the load that took its place in the module table in the meantime. That load is then reported before the INIT of its own module has ended, so the commands that INIT registers can be missing at first: send the command again a moment later. The task that is woken is alive, so memory is not at risk. This has not been measured on a board.
- **A module that did not fault can be stopped.** This happens when module code faults on a task that ESPM does not follow (not the module's own task, not a task made with `task_create`, not a task the host lent to the module). ESPM then has only a name that the fault handler noted for the core.
  - On a chip with two cores the task can have moved to the other core before that name is read back.
  - Two modules that fault at nearly the same time can overwrite each other's name; the module taken down can then be another one.
  - For a task that ESPM does follow, the module is found from the task itself. When that disagrees with the noted name, ESPM logs `the trampoline noted '<name>' for a task that belongs to '<module>'` and takes down the module that owns the task.
  - This has not been measured on a board.
- **Small leaks on rare paths.** A module that faults, or is stopped by force, while its `espm_init` runs leaves a 12 byte allocation behind. When more tasks have faulted than the table that notes them can hold (32 with the default `ESPM_MAX_MODULES`), the next one stays parked and its module stays loaded until it is stopped or its watchdog expires.

### For integrators

- **Ask again after recycling a borrowed task.** After `espm_registry_recycle_borrower`, ask for the module to be stopped again with `espm_registry_unload`: a module that an earlier stop gave up on is freed only by a new stop.
- **The hooks can run twice for one module.** `espm_usb_detach_on_teardown` and `espilon_cmd_unregister_by_module` can be called more than once for the same module (once when a stop is turned away by a call that cannot be interrupted, and again when the module is taken down), so they must be idempotent.
- **Recycling covers ESPM's locks only.** What a recycled task holds outside ESPM (the NVS lock, lwIP's, the modem's command lock, the console, a bus) stays taken, and the wait for the other core is bounded to 100 ms. See [Recycling a stuck task](INTEGRATION.md#recycling-a-stuck-task).
- **A task ESPM does not follow is ended when module code faults on it.**
  - ESPM takes down the module whose code faulted, then ends the task the fault happened on, unless that task is one the host lent to the module (those are suspended and left to the host, see [Recycling a stuck task](INTEGRATION.md#recycling-a-stuck-task)).
  - A task the registry does not follow is ended like a module's own. If it is a task that the whole firmware shares (the `esp_timer` task, the NimBLE host task, the TinyUSB task), the service it provided stops, and ESPM does not start it again.
  - Run module code only on tasks the registry follows: the module's own task, a task made with `task_create`, or a host task between `espm_registry_enter` or `espm_registry_set_borrower` and `espm_registry_leave` (see [Running module commands](INTEGRATION.md#running-module-commands)).
  - No call of the syscall table hands a function of a module to those system tasks (a `cmd_register` handler runs where the host dispatches it, a `task_create` function on a task of its own), so this is not known to be reachable from a module as shipped.

---

## Security model

| Constraint | Detail |
|-----------|--------|
| **Signature required** | With verification on (`verify = true`, the default), the loader accepts a blob only if its HMAC-SHA256 verifies, before it validates or relocates anything. Blob = 32-byte HMAC, then the ELF; key = `HKDF-SHA256(master_key, no salt, info "espm-sign")`; the comparison is constant-time. |
| **ELF validated before it is copied** | Section sizes, alignments, table offsets, symbols and relocations are checked against the size limits and against the image, and the executable block is zeroed when it is allocated. A module that does not pass is refused (`ESPM_ERR_INVALID`, `ESPM_ERR_RELOC`). |
| **MALLOC_CAP_EXEC blocked** | `caps_malloc` returns NULL when `MALLOC_CAP_EXEC` is asked for: a module cannot allocate executable memory itself. |
| **GPIO whitelist** | Flash/PSRAM bus pins and non-existent pins are blocked, per target (see GPIO restrictions). Refused with `-EPERM`. |
| **Bus possession** | A UART/I2C (and other bus) port taken by one module is refused (`-EBUSY`) to another, and released at unload and at panic/watchdog kill. The driver stays installed with the old owner's state until the next claimant, who gets it removed and installed afresh. |
| **task_create limits** | Stack <= 8192 bytes (8 KB; the unit is bytes, not words). A priority above the ceiling (`CONFIG_ESPM_MODULE_TASK_PRIO_MAX`, 4 by default, always below 8, the priority of the watchdog and of `espm_reap`) is lowered to it, not refused, for the tasks made with `task_create` and for the main task of a module. At most 16 child tasks alive, all modules together. Anything the registry cannot follow (a caller that belongs to no module, a module being stopped, the 17th child) is refused with -1, so that no task exists that the teardown of a module cannot see. |
| **Memory zeroed** | Module code and data are zeroed before they are freed (`mod_stop`, `mod_purge`, a failed load). |
| **No flash persistence** | The module image lives in RAM only. Power cycle = clean slate, unless persistence is enabled (`ESPM_PERSIST_ENABLE`) and requested when the module is loaded. |
| **Not a sandbox** | A module is native code in the firmware's address space. These checks cover the syscall interface, not arbitrary memory access: a signed module is trusted code. |

See [CRYPTO.md](CRYPTO.md) for module signing. The full key hierarchy is in the [firmware CRYPTO.md](https://github.com/EspilonOrg/Espilon-Firmware/blob/main/docs/CRYPTO.md).
