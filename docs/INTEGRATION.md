# Integrating ESPM

The detail behind the [README](../README.md): chip notes, the module lifecycle, how a module blob is signed and delivered, the full syscall list, the agent message protocol, the Kconfig options, and the contract between ESPM and the firmware that embeds it. For the per-syscall signatures and the known limitations, see [ESPM.md](ESPM.md).

## Chip details

**PSRAM exec (S3):** modules load to data bus `0x3C...`, execute via instruction bus alias `+0x06000000`. Cache flushed automatically before jump.

**Panic isolation:** a module-aware exception handler identifies the faulting task, takes down the module that the registry knows that task under, and leaves the others running.

- On Xtensa this uses `xt_set_exception_handler()`. On RISC-V (C3/C6) it requires a vendored ESP-IDF patch (`patches/riscv-vectors-espm-panic.patch` in Espilon-Firmware) redirecting `panic_from_exception` to `espm_riscv_exception_entry()`.
- Hardware-verified on C6; C3 uses the identical code path but is untested.
- On a fault, the faulting task parks itself (it is suspended), and a small ESPM task, `espm_reap`, created by `espm_registry_init`, takes the module down and ends the task.
- A task that the host lent to a module (the command worker running one of its handlers) is suspended and never deleted by ESPM. The host deletes it, through `espm_registry_recycle_borrower`, when it recycles it. A host that never does keeps a suspended task and its stack, which is a leak and not a corruption.
- A task that the registry does not follow is ended instead, and ESPM can then name the wrong module for it: see the limits under [Known limitations](ESPM.md#known-limitations).

**BLE:** not started at boot. A module calls `ble_controller_init()` before any other BLE syscall, and `ble_controller_deinit()` when it is done. Espilon-Firmware builds BLE for the ESP32-C3, ESP32-C6 and ESP32-S3 (not for the ESP32-S3 rev v0.2 build, nor for the classic ESP32); on a build without BLE the `ble_*` syscalls return an error.

**Chip notes.**

- **ESP32 (Xtensa LX6):** the module memory is shared with the WiFi stack. BLE is not available: the IRAM is too small for NimBLE.
- **ESP32-S3 v0.2:** BLE is not available because of a silicon erratum (`esp_bt_controller_enable()` causes an asynchronous ROM crash). In Espilon-Firmware use the `esp32s3-noble` release set. `configs/esp32s3-v0.2` is an older profile, still buildable by name.
- **ESP32-S3 v0.3+:** same as v0.2, but BLE works. Initialise it on demand with `ble_controller_init()`, not at boot. Use `configs/esp32s3`.
- **ESP32-C6:** needs the ESP-IDF patch `patches/riscv-vectors-espm-panic.patch` (shipped with Espilon-Firmware): its build stops with an error if the patch is not applied to the ESP-IDF checkout of a RISC-V target. The loader needs `CONFIG_ESP_SYSTEM_PMP_IDRAM_SPLIT=n` to allocate executable memory.
- **ESP32-C3:** same constraints as the C6, except that the setting is `CONFIG_ESP_SYSTEM_MEMPROT_FEATURE=n`. Panic isolation uses the same code path as the C6 and is not hardware-verified on this chip. The C3 is in the Espilon-Firmware release matrix (`esp32c3-ble`, `esp32c3-noble`); what was validated on silicon is stated in the notes of each release.
- Espilon-Firmware's `configs/esp32c6` and `configs/esp32c3` set those executable-memory options.

---

## Module Lifecycle

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="img/espm-lifecycle-dark.svg">
  <img alt="Module lifecycle: receiving, verifying, relocating, running; invalid is rejected; mod_stop, watchdog timeout and panic all end with the module's IRAM zeroed" src="img/espm-lifecycle.svg">
</picture>

Up to `ESPM_MAX_MODULES` (default 8) modules run concurrently. Each gets:
- Its own FreeRTOS task, named after the module, which runs `espm_init`, then `espm_exec`, then waits for the stop request and runs `espm_stop`, at a priority of at most `ESPM_MODULE_TASK_PRIO_MAX` (4 by default)
- An optional watchdog: a timeout of 100 ms or more given at load time (0 = none), fed by `watchdog_feed()` from that task. Espilon-Firmware's `mod_load` uses 30 s unless told otherwise. When the deadline passes, the task is asked to stop and has 200 ms to leave by itself before it is deleted; while it is inside a modem or NVS call, the deadline is pushed out for the length of the call (see [Calls that are not interrupted](ESPM.md#calls-that-are-not-interrupted))
- Its own code and data allocation (IRAM or PSRAM), zeroed before it is freed

How a stop is carried out, and the limits of stopping and of fault handling, are in [docs/ESPM.md](ESPM.md#known-limitations).

---

## Compiling and signing a module

### Compile

The compile command and its flags are in one place: [Compile a module](WRITING-MODULES.md#compile-a-module). Put the ESP-IDF toolchains in `PATH` (`xtensa-esp32-elf-gcc` and `riscv32-esp-elf-gcc` ship with ESP-IDF's tools). The output is a relocatable ELF object.

### Signing and delivery

C3PO compiles, signs and delivers modules for Espilon-Firmware; it is not public yet, and no public tool does this today. The blob that ESPM accepts is simple, so you can produce it yourself with the recipe below:

- `blob = HMAC || ELF`, where `ELF` is the compiled object and `HMAC` is the 32-byte HMAC-SHA256 of `ELF`.
- The HMAC key is 32 bytes: `HKDF-SHA256(master_key, no salt, info = "espm-sign")`, the key that `espm_verify_init()` derives on the device (see [src/espm_verify.c](../src/espm_verify.c) and [CRYPTO.md](CRYPTO.md)).

Manual recipe, with Python 3 and the `cryptography` package. `master_key` is the 32-byte master key of the board (the one the server holds for it) and `module.o` is the compiled object:

```python
from cryptography.hazmat.primitives import hashes, hmac
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

master_key = bytes.fromhex(open("master_key.hex").read().strip())   # 32 bytes
elf = open("module.o", "rb").read()

sign_key = HKDF(algorithm=hashes.SHA256(), length=32, salt=None, info=b"espm-sign").derive(master_key)
h = hmac.HMAC(sign_key, hashes.SHA256())
h.update(elf)
open("module.signed", "wb").write(h.finalize() + elf)   # 32-byte signature, then the ELF unchanged
```

`salt=None` means no salt, which HKDF treats as a string of 32 zero bytes (RFC 5869). The blob is the 32-byte signature followed by the ELF unchanged, so `tail -c +33 module.signed` gives back `module.o`. The key is per board: a blob signed with one board's key is refused by another.

This recipe produced, for the same module and key, a blob identical byte for byte to the one C3PO's signer produces, and changing one bit of the ELF changes the signature. It was checked on the host only: the blob was not loaded on a board in that check.

- Getting the blob to the device is up to the firmware that embeds ESPM. Espilon-Firmware does it with its `mod_chunk` and `mod_load` commands.

---

## Syscall Reference

All calls go through `espm_sys_t`. Modules never access ESP-IDF or hardware directly.

| Category | Syscalls |
|----------|---------|
| **System** | `malloc` `free` `printf` `snprintf` `reboot` `delay_ms` `delay_us` `random` `random_bytes` `get_free_heap` `get_time_us` `get_tick_count` `get_chip_info` |
| **Memory** | `caps_malloc` `caps_free` `caps_get_free` |
| **WiFi STA** | `wifi_init_sta` `wifi_deinit` `wifi_scan_start` `wifi_scan_get` `wifi_connect` `wifi_disconnect` `wifi_get_ap_info` `wifi_set_channel` `wifi_set_mac` |
| **WiFi AP** | `ap_start` `ap_stop` `ap_get_clients` `napt_enable` |
| **802.11 Raw** | `wifi_80211_tx` `promisc_start` `promisc_stop` `promisc_read` `arp_send` |
| **Sockets** | `sock_create` `sock_connect` `sock_send` `sock_recv` `sock_close` `sock_bind` `sock_listen` `sock_accept` `sock_select` `sendto` `recvfrom` `setsockopt` |
| **Network** | `dns_resolve` `get_local_ip` `get_arp_mac` `icmp_ping` |
| **BLE** | `ble_controller_init` `ble_controller_deinit` `ble_scan` `ble_adv_start` `ble_adv_stop` `ble_set_addr` `ble_connect` `ble_disconnect` `ble_gatt_discover` `ble_gatt_chars` `ble_gatt_read` `ble_gatt_write` `ble_gatt_subscribe` `ble_gatt_notify_poll` `ble_gatt_set_timeout` |
| **UART** | `uart_init` `uart_write` `uart_read` `uart_write_timeout` `uart_init_ex` `uart_send_break` `uart_poll_event` |
| **I2C** | `i2c_init` `i2c_write` `i2c_read` `i2c_xfer` `i2c_slave_init` `i2c_slave_set_response` `i2c_slave_poll_write` |
| **SPI** | `spi_init` `spi_transfer` `spi_slave_init` `spi_slave_arm` `spi_slave_poll_result` |
| **GPIO** | `gpio_set_dir` `gpio_set` `gpio_get` `gpio_set_mask` `gpio_get_mask` |
| **ADC / DAC / PWM / pulse counter** | `adc_init` `adc_read_raw` `adc_read_mv` `dac_init` `dac_write` `pwm_init` `pwm_set_duty` `pwm_stop` `pcnt_init` `pcnt_get_count` `pcnt_clear` |
| **CAN (TWAI)** | `twai_init` `twai_send` `twai_recv` `twai_get_status` `twai_recover` |
| **RMT / 1-Wire** | `rmt_tx_init` `rmt_tx_symbols` `rmt_rx_init` `rmt_rx_symbols` `onewire_init` `onewire_reset` `onewire_write_byte` `onewire_read_byte` `onewire_search_rom` |
| **Crypto** | `sha256` `hmac_sha256` `chacha20` `crypto_encrypt` `crypto_decrypt` `hw_trng` `hw_aes_block` `hw_sha256` |
| **Tunnel (ABI 2)** | `tun_begin` `tun_seal` `tun_open` |
| **Hardware state** | `hw_secure_boot` `hw_jtag_disabled` `hw_mac_raw` |
| **Strings / memory** | `strlen` `strcmp` `strncmp` `memcpy` `memset` `memcmp` |
| **Encoding** | `hex_encode` `base64_encode` |
| **Tasks** | `task_create` `task_exit` `task_notify_wait` `task_notify_by_name` `watchdog_feed` `should_exit` |
| **Sync** | `mutex_create` `mutex_take` `mutex_give` `mutex_delete` `queue_create` `queue_send` `queue_recv` `queue_delete` |
| **NVS** | `nvs_set` `nvs_get` `nvs_del` |
| **Agent** | `msg_info` `msg_result` `msg_error` `msg_data` `cmd_register` `cmd_unregister` |
| **Modem / GPRS** | `modem_at` `modem_signal` `modem_sms_send` |
| **Logging** | `log_write` |
| **USB device (ESP32-S3)** | `usb_dev_config` `usb_dev_start` `usb_dev_stop` `usb_dev_mounted` `usb_dev_poll_event` `usb_hid_add` `usb_hid_ready` `usb_hid_send` `usb_hid_poll_output` `usb_msc_add` `usb_msc_set_block` `usb_msc_get_pending_read` `usb_msc_wait_block_ready` `usb_cdc_add` `usb_cdc_write` `usb_cdc_read` `usb_net_add` `usb_net_rx` `usb_net_tx` `usb_query_liveness` |
| **USB raw (ESP32-S3)** | `usb_raw_set_descriptors` `usb_raw_declare_control` `usb_raw_declare_default` `usb_raw_endpoint_write` `usb_raw_endpoint_read` `usb_raw_poll_setup` `usb_raw_mode` `usb_raw_enum_reset` `usb_class_declare_malformation` |

Signatures and contracts are in [docs/ESPM.md](ESPM.md); the comments in `include/espm_module.h` are the reference.

Some syscalls have no macro in `espm.h`: the USB raw group and the bus and signal families at the end of the table (the combined transfers `uart_write_timeout` and `i2c_xfer`, SPI, ADC, TWAI, RMT, 1-Wire, the slave roles, UART framing, DAC, PWM, pulse counter and the GPIO group). Call them as `sys->name(...)`. A USB device slot that the host firmware leaves unwired answers `-ENOSYS`, the 9 USB raw slots answer `USB_ERR_NOT_READY`, and `gpio_set_mask` and `gpio_get_mask` always answer `-ENOSYS`.

Call a syscall from a task: the module's own task, a task made with `task_create`, or a command handler. A module calls no syscall from an interrupt service routine (ISR) or any other interrupt context. Several syscalls take FreeRTOS locks or wait, which FreeRTOS does not allow there, and nothing in ESPM refuses such a call: what it does is undefined.

> New syscalls are **appended** at the end of `espm_sys_t`, never inserted. Inserting
> one shifts every following offset and silently breaks every module already compiled
> against the previous layout. That is why `delay_us`, `should_exit` and the GATT
> client additions sit at the tail rather than beside their thematic neighbours.

---

## Agent Message Protocol

Every command calls `msg_result` to signal completion; a client that waits for it blocks until its timeout otherwise. The message types are those of the Espilon-Firmware management protocol (`AgentMsgType` in its `components/nanopb/c3po.proto`).

| Function | Type | Purpose |
|----------|------|---------|
| `msg_info(tag, text, rid)` | `AGENT_INFO` | Progress line, human-readable output |
| `msg_result(tag, text, rid)` | `AGENT_CMD_RESULT` | Command done, operator stops waiting |
| `msg_error(tag, text, rid)` | `AGENT_ERROR` | Error line, always follow with `msg_result` |
| `msg_data(tag, buf, len, eof, rid)` | `AGENT_DATA` | Binary or structured data |

Background commands must call `msg_result` from their background task, not from the command handler.

For 1.5 seconds after `ap_start` or `ap_stop`, the `msg_*` calls return false and send nothing, because the WiFi mode switch disturbs the link. Send what you need before the switch, or wait.

---

## Configuration

| Kconfig option | Default | Description |
|----------------|---------|-------------|
| `ESPM_VERIFY_ENABLE` | `y` | Read by Espilon-Firmware's module loader, which sets `verify` in `espm_load_config_t` from it: HMAC-SHA256 verification before load. ESPM itself only looks at `verify`; with it off, unsigned modules load |
| `ESPM_MAX_MODULES` | `8` | Max simultaneous modules (1-16); also sizes the watchdog table |
| `ESPM_MAX_CODE_SIZE` | `65536` | Max code bytes per module (4096-131072); a larger module is refused |
| `ESPM_MAX_DATA_SIZE` | `32768` | Max data bytes per module (1024-65536); a larger module is refused |
| `ESPM_WATCHDOG_CHECK_MS` | `500` | Watchdog poll interval in ms (100-60000) |
| `ESPM_MODULE_TASK_PRIO_MAX` | `4` | Priority ceiling (1-7) of the tasks a module makes with `task_create` and of its main task: a request above it is lowered to it, never refused. Keep your firmware's control tasks above it, and below 8, the priority of ESPM's watchdog and `espm_reap` |
| `ESPM_PERSIST_ENABLE` | `n` | Save modules in NVS and reload them at boot (`espm_persist_*`) |
| `ESPM_STORE_ENABLE` | `n` | Experimental, see below |

Persistence stores each signed blob in the `espm` NVS namespace under the module's name, with its core and timeout, and reloads it at every boot with verification on. Keep names to 13 characters or fewer (the metadata keys use the first 13). ESPM keeps no record of failed loads: a module that takes the device down while loading will do it again on the next boot.

### Experimental: store, certs and buffer

`espm_store.h`, `espm_certs.h` and `espm_buffer.h` (enabled by `ESPM_STORE_ENABLE`, off by default) mount a SPIFFS partition named `store` to keep TLS certificates and a ring buffer of data captured while the operator is unreachable. They are experimental: no Espilon-Firmware image builds them (`CONFIG_ESPM_STORE_ENABLE` is set in none of its configs). Their host test, `test_host/store/run.sh` (also run by `test_host/run.sh`), compiles `src/espm_buffer.c`, `src/espm_persist.c`, `src/espm_store.c` and `src/espm_certs.c` on the host against fakes (an in-memory NVS and stubbed SPIFFS calls), so it checks their logic, not their behaviour on a real `store` partition. Do not build on them yet: their API may still change.

---

## Integration

ESPM is an ESP-IDF component (`idf_component.yml` asks for ESP-IDF 5.0.0 or later; it is built and tested with 5.3.2). Add it as a submodule in your own project:

```bash
git submodule add https://github.com/EspilonOrg/ESPM.git components/espm
```

`CMakeLists.txt` registers it. It needs these ESP-IDF components:

- Always: `heap`, `esp_timer`, `esp_system`, `esp_hw_support`, `esp_rom`, `freertos`, `log`, `mbedtls`, `driver`, `lwip`, `esp_netif`, `esp_wifi`, `nvs_flash`.
- On Xtensa chips: `xtensa`.
- Privately: `esp_adc`, `esp_driver_rmt`, `esp_driver_ledc`, `esp_driver_pcnt`, `esp_driver_dac`, and `bt` when NimBLE is enabled.

Some syscalls are compiled only if your sdkconfig defines a symbol; Espilon-Firmware defines them from its own Kconfig:

- `CONFIG_NETWORK_WIFI`: `wifi_init_sta` and `wifi_deinit`.
- `CONFIG_NETWORK_GPRS`: the `modem_*` syscalls, which also call `gprs_dce_get()` to get the modem handle.

### What your firmware provides

ESPM calls these functions and this variable, which your firmware has to define. They are the link to the operator (the names say C3PO, the operator server, which is not public yet). If you have no operator channel, define them as stubs:

```c
#include "espm_module.h"   /* not espm.h: its macros would rename these functions */

volatile bool g_c3po_connected = false;   /* true while the operator channel is up */
int  espilon_cmd_register(const char *name, espm_cmd_handler_t handler,
                          const char *module_name, void *module_ctx) { return -1; }
void espilon_cmd_unregister(const char *name) {}
bool msg_info  (const char *src, const char *msg, const char *req) { return false; }
bool msg_result(const char *src, const char *msg, const char *req) { return false; }
bool msg_error (const char *src, const char *msg, const char *req) { return false; }
bool msg_data  (const char *src, const void *data, size_t len, bool eof, const char *req) { return false; }
int  crypto_encrypt(const uint8_t *plain, size_t plain_len, uint8_t *out, size_t out_cap) { return -1; }
int  crypto_decrypt(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap) { return -1; }
```

The names are historical (they date from the Espilon operator server) and ESPM imposes them on any integrator: define them even if your firmware has no C3PO.

- `espilon_cmd_register` publishes a command for a module (the `cmd_register` syscall calls it) and returns 0 on success.
- The `msg_*` functions send a line or a data chunk to the operator and return false when they could not. The `msg_*` syscalls send nothing while `g_c3po_connected` is false.
- `crypto_encrypt` and `crypto_decrypt` return the output length, or -1, and back the syscalls of the same names.

Three more groups are optional (weak), and the last item is a note:

- `void espilon_cmd_unregister_by_module(const char *module_name)` removes every command of a module at unload.
- A firmware that owns a USB stack can provide `void espm_usb_detach_on_teardown(const char *name)` and `void espm_usb_force_shutdown(void)` for the USB teardown.
- A firmware that provides the encrypted tunnel defines `espm_fw_tun_begin`, `espm_fw_tun_seal` and `espm_fw_tun_open`, with the same signatures as the `tun_*` syscalls. Without them the `tun_*` syscalls answer `-ENOSYS`.
- `espilon_cmd_unregister_by_module` and `espm_usb_detach_on_teardown` can be called more than once for the same module, so they must be idempotent.

### Start-up

1. `espm_verify_init(master_key, len)` derives the signing key (HKDF-SHA256, no salt, info `espm-sign`). Call it before the first load with verification on, then erase your copy of the master key: ESPM keeps only the derived key. It returns `ESPM_ERR_INVALID` for a NULL key, a zero length or a failed derivation, and without a key every load with verification on is refused, so a firmware should act on that result (the short example below leaves it unchecked).
2. `espm_registry_init()` builds the syscall table, starts the per-module watchdog task and `espm_reap`, the task that ends what a fault leaves behind (both at priority 8, with 6144 bytes of stack), and installs the panic-isolation hooks. It returns `ESPM_ERR_ALLOC` and installs no hook when `espm_reap` cannot be created, so a firmware should act on its result.
3. With `ESPM_PERSIST_ENABLE`: `espm_persist_init()`, then `espm_persist_autoload()` to reload the modules saved earlier.

### Load and unload a module

```c
#include "espm_registry.h"
#include "espm_verify.h"

void start_espm(const uint8_t *master_key, const void *blob, size_t blob_size)
{
    espm_verify_init(master_key, 32);
    espm_registry_init();

    espm_load_config_t cfg = ESPM_LOAD_CONFIG_DEFAULT();
    cfg.name       = "mymod";        /* at most 15 characters */
    cfg.data       = blob;           /* [32-byte HMAC][ELF] */
    cfg.data_size  = blob_size;
    cfg.timeout_ms = 30000;          /* watchdog: 0 = none, otherwise at least 100 */
    if (espm_registry_load(&cfg) == ESPM_OK) {
        /* INIT has ended, or 5 s have passed (the load waits at most that long for it); the module's task is running */
        espm_registry_unload("mymod");
    }
}
```

`ESPM_LOAD_CONFIG_DEFAULT()` sets `core_id` to `ESPM_CORE_ANY`, `stack_size` to 4096, `priority` to `ESPM_MODULE_TASK_PRIO_MAX` (4 by default) and `verify` to true.

- A `priority` above `ESPM_MODULE_TASK_PRIO_MAX` is lowered to it, never refused, and 0 or less means the default.
- Leave `verify` on: with it off the blob is the bare ELF and nothing checks it.
- A `core_id` the chip does not have is refused.
- `espm_registry_list` copies the loaded modules under the registry lock.
- `espm_registry_find_by_pc` finds the module that owns a code address without locking, so it is safe in an exception handler.
- `espm_load` and `espm_unload` are the loader proper, below the registry.

Besides `ESPM_OK` and `ESPM_ERR_NOT_FOUND`, `espm_registry_unload(name)` can return `ESPM_ERR_BUSY`. It means that the stop was not carried out, had no effect beyond recording the request, and can be asked again. Two causes:

- The module is still loading (`mod_load` has not finished with it).
- One of its tasks is inside a call that cannot be interrupted (`modem_at`, `modem_signal`, `modem_sms_send`, `nvs_set`, `nvs_get`, `nvs_del`, for at most 300 s). The module then sees the request with `should_exit()` as soon as the call returns.

A host that ignores a BUSY leaves the module running: it must ask again.

A task that enters such a call while the stop is already under way, and is still inside when the wait for it is over, does not turn the stop into a BUSY that has acted. The stop is carried through as far as it can go, the module is marked dying and the answer is `ESPM_OK`; the task ends when the call returns, which completes the teardown.

`espm_verify_deinit()` erases the derived signing key, the one piece of key material ESPM holds after `espm_verify_init()`; it is the only way to remove it from RAM before a reset. Until the next successful `espm_verify_init()`, a load with verification on is refused, and the two layers answer differently:

- `espm_registry_load` returns `ESPM_ERR_SIGNATURE`. It reports every refusal by the verifier that way and does not pass the verifier's code on, so this is what an integrator sees.
- `espm_verify_blob`, called directly, returns `ESPM_ERR_INVALID` ("key not initialised").

Modules that are already running are not affected: verification happens at load time only. Calling it twice is harmless. It is not safe against a load in progress, so call it when no module is being loaded. It does not erase the master key: do that yourself, as soon as `espm_verify_init()` has returned. Do not call it right after `espm_verify_init()`: every later load with verification on would be refused. It is for a firmware that wants the key out of RAM once it has finished loading modules. Nothing in ESPM calls it.

### Running module commands

Commands that modules publish through `espilon_cmd_register` are dispatched by your firmware.

- Bracket every call into module code with `espm_registry_enter(name)` and `espm_registry_leave(name)`.
- `espm_registry_enter` returns false when the module is absent or already being torn down. Then do not call the handler and do not call `espm_registry_leave`.
- If the handler runs on another task than the one that took the borrow, call `espm_registry_set_borrower(name)` from that task (and `espm_registry_clear_borrower(name)` when it is gone), so that tasks the handler creates are attributed to the module.
- Run module code only on a task the registry follows: a fault in module code on any other task ends that task (see [Known limitations](ESPM.md#known-limitations)).

### Recycling a stuck task

If your command worker is stuck in a handler and you decide to replace it, do not call `vTaskDelete` on it yourself. A task deleted inside a section of the registry's lock or of the watchdog's lock leaves that lock taken for good, and the next `mod_list` waits forever; on a chip with two cores the task can still be running on the other core when `vTaskDelete` returns. Two calls delete it for you, in one hold of both locks, and wait until no core runs it:

| Call | Use it when | Answers |
|------|-------------|---------|
| `espm_registry_recycle_borrower(name, task)` | `task` is running a handler of module `name`, so it is the borrower the registry holds for that module | `ESPM_OK`: `task` is deleted and the borrower is cleared; you still give the borrow back with `espm_registry_leave`, and you do NOT delete the task yourself. `ESPM_ERR_NOT_FOUND`: no such module, or the borrower is another task; nothing was done and the task is still yours. `ESPM_ERR_INVALID`: `name` is NULL or empty, or `task` is NULL or the calling task. `ESPM_ERR_BUSY`: see below |
| `espm_registry_delete_host_task(task)` | `task` is a task of your own that the registry does not follow: the worker running a handler built into the firmware, or whose borrow has moved on (the call above answered `ESPM_ERR_NOT_FOUND`) | `ESPM_OK`: `task` is deleted and its handle is gone, do not delete it again. `ESPM_ERR_INVALID`: `task` is NULL, the calling task, or a task the registry follows (the main task of a module, a child made with `task_create`, a borrower, `espm_reap`); nothing was done. `ESPM_ERR_BUSY`: see below |

- `ESPM_ERR_BUSY` means the task is inside a call that cannot be interrupted (`modem_at`, `modem_signal`, `modem_sms_send`, `nvs_set`, `nvs_get`, `nvs_del`; at most 300 s). Nothing was done and the borrower is unchanged: ask again later, the next command being the natural retry. Do NOT delete the task yourself, its lock would stay taken for the whole firmware.
- The wait for the other core is bounded to 100 ms. Past it the call answers `ESPM_OK` all the same and logs that a core may still execute the task (a task stuck with interrupts off). ESPM's two locks are held for the length of the wait.
- Only what ESPM records is covered. What the task holds outside ESPM (the NVS lock, lwIP's, the modem's command lock, the console, a bus) stays taken, and a task that the registry does not follow has no protected call to keep it from being deleted inside those.
- If you hold a lock of your own around the call, take yours first and ESPM's after, never the other way round.
- When module code faults on a task you lent (a handler on your worker), ESPM suspends the task instead of deleting it. You delete it, once, when you recycle it. A host that never does keeps a suspended task and its stack: a leak, not a corruption.
- After `espm_registry_recycle_borrower` returned `ESPM_OK`, ask for the module to be stopped again with `espm_registry_unload`: a module that an earlier stop gave up on is freed only by a new stop. Espilon-Firmware asks for that stop itself, for the module whose handler overran, once the worker is replaced.
