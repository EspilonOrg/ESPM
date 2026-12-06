# Changelog

All notable changes to ESPM, newest first.

ESPM carries two numbers. `ESPM_VERSION` is the release (1.0.0). `ESPM_API_VERSION` numbers the shape of the syscall table `espm_sys_t` that modules are compiled against: it changes only when that shape changes, not when a release is cut (see [The ABI rule](CONTRIBUTING.md#the-abi-rule)).

## 1.0.0 (module ABI 2) - 2026-12-06

First release from this repository.

Versions before 1.0.0, including an earlier 0.2.0 that was published from a repository that is now retired, are unsupported. Rebuild any module made against one of them with these headers.

### Module ABI

- The syscall table is frozen as ABI 2 (`ESPM_API_VERSION` 2): `espm_sys_t` holds 192 syscalls (function pointers) and the data field `api_version`. A new syscall can only be added at the end of the table, together with a higher `ESPM_API_VERSION`; the host tests fail on any other change to the table.
- ABI 2 appends three tunnel syscalls at the end of the table, `tun_begin`, `tun_seal` and `tun_open`; nothing before them moved. A module built against ABI 1 still loads and runs. The table grew from 189 to 192 syscalls, and `espm_sys_t` from 1520 to 1544 bytes on a 64-bit host.
- `espm.h` stamps every module with the `ESPM_API_VERSION` it was built against. The loader refuses a module that asks for a higher version than the firmware provides.
- `espm_sockaddr_t` (in `espm.h`) has the layout of lwIP's `struct sockaddr_in`: `sin_len` first, then an 8-bit `sin_family` (not the 16-bit one of Linux), because `sock_connect`, `sock_bind`, `sendto` and `recvfrom` pass the address to lwIP unchanged. Set the members by name, as the example in `espm.h` does. A positional initializer such as `{ AF_INET, htons(port), ip }` still compiles without an error, but it now puts `AF_INET` in `sin_len`, the port in `sin_family` and so on, so the address is wrong.
- A syscall slot that the host firmware may leave unwired answers `-ENOSYS` instead of jumping to address 0. This covers the 20 USB device slots; the 9 USB raw slots answer `USB_ERR_NOT_READY`. `gpio_set_mask` and `gpio_get_mask` are in the table for ABI stability and always answer `-ENOSYS`.

### Loader

- The loader checks a module's structure before it copies or relocates anything. It refuses (`ESPM_ERR_INVALID`) a module whose section sizes, alignments or table offsets do not fit the configured limits (`ESPM_MAX_CODE_SIZE`, `ESPM_MAX_DATA_SIZE`), whose section, symbol, string or relocation tables are malformed or misaligned, that has no valid section-name table, whose `module_entry` is not inside an executable section, or that defines a symbol outside its section. Alignment padding counts toward the size limits.
- Only PROGBITS and NOBITS sections can be loaded. An allocated section of any other type (for example `.init_array`) makes the module invalid, and REL relocation sections are refused (modules use RELA).
- `espm_required_api` is read from inside its own section, and a relocation is checked against the block that was really allocated.
- The executable block is zeroed right after it is allocated.
- A misaligned `R_XTENSA_32` target is refused (`ESPM_ERR_RELOC`) instead of faulting.
- `espm_verify_deinit` erases the derived signing key. Until the next successful `espm_verify_init`, `espm_registry_load` with verification on refuses every module with `ESPM_ERR_SIGNATURE` (it reports every refusal by the verifier that way), and `espm_verify_blob` called directly returns `ESPM_ERR_INVALID`. Modules that are already loaded are not affected. It does not erase the master key, and it is not safe against a load in progress.

### Tasks and watchdog

- `task_create` creates a task and records it as a child of the calling module in one step. A child that runs and exits before its creator returns can no longer leave a stale record for the module's teardown to act on.
- `task_create` returns -1, and creates nothing, when the registry could not follow the new task, because the teardown of a module only stops the tasks it follows. That is the case when the calling task belongs to no loaded module, when its module is being stopped, and when 16 child tasks are already alive. The limit of 16 is shared by every loaded module, not granted to each. A child gives its place back when it calls `task_exit`.
- The per-module watchdog serves one expired module at a time and never acts on a task handle or a slot that was released. Stopping a module while another module's watchdog expires is safe, and a slot is not given to a new module until the registry knows the previous owner is gone.
- `espm_registry_load` refuses a `core_id` that the chip does not have (`ESPM_ERR_INVALID`) instead of letting the RTOS assert. `ESPM_CORE_ANY` is always valid.
- `task_create` lowers the priority a module asks for to a ceiling instead of refusing it, and the main task of a module is held to the same ceiling. The ceiling is `CONFIG_ESPM_MODULE_TASK_PRIO_MAX` (1 to 7, 4 by default): a request for 6 runs at 4, a request for 2 runs at 2, and `ESPM_LOAD_CONFIG_DEFAULT()` gives the ceiling. A negative priority is still refused. The ceiling is always below 8, the priority of the watchdog and of `espm_reap`, and the firmware that embeds ESPM is expected to keep its own control tasks above it, so that a module that loops or floods the link cannot starve the channel that stops it.
- When the deadline of a module's watchdog passes, ESPM asks the task to stop first: `should_exit()` turns true and the task is notified, and the watchdog waits 200 ms before it deletes the task. A task that leaves in that time (it polls `should_exit()` or waits in `task_notify_wait`) ends by itself and runs its STOP.
- `mod_stop` makes `should_exit()` true at once and waits up to 500 ms, looking every 10 ms, for the task to leave by itself before it deletes it.

### Faults, stopping and the host

- A task that faults in module code is parked (suspended) and ended by `espm_reap`, a task of ESPM's (priority 8, 6144 bytes of stack) that `espm_registry_init` creates; `espm_registry_init` returns `ESPM_ERR_ALLOC`, and installs no fault hook, if `espm_reap` cannot be created. A task that the host lent to a module (the command worker running one of its handlers) is suspended and not deleted: the host deletes it when it recycles it.
- `ESPM_ERR_BUSY` (-13) is added at the end of `espm_err_t`: nothing was done and the call can be made again later. `espm_registry_unload` returns it for a module that `mod_load` has not finished with, and for a module whose main task is inside a call that cannot be interrupted, and for a stop under way that has not finished within the teardown wait. `ESPM_OK` means the module is gone from the registry, never that it will be. After a BUSY the stop stays pending: the main task comes back to the module with `should_exit()` true when it leaves its region, then the stop runs normally (STOP, 500 ms, forced delete). A handler that does not poll `should_exit()` runs to its natural end and the last context out frees the module, listed ORPHANED (transient) until then. A teardown started by the last child ends on the reaper stack.
- `modem_at`, `modem_signal`, `modem_sms_send`, `nvs_set`, `nvs_get` and `nvs_del` are calls that cannot be interrupted, for at most 300 seconds: while a task of a module is inside one, nothing deletes that task (not the watchdog, not `mod_stop`, not the host's recycling of its command worker) and the module is not freed under it. The watchdog deadline of the module's own task is pushed out for the length of the call, and the return from the call feeds it. A module that has been taken down gets -1 from these calls. See [docs/ESPM.md](docs/ESPM.md#calls-that-are-not-interrupted).
- `modem_at` refuses a `timeout_ms` above 120000 (`ESPM_MODEM_TIMEOUT_MAX_MS`) with -1 and sends nothing; the bound exists so that a wait always fits in the 300 seconds.
- `espm_registry_recycle_borrower` and `espm_registry_delete_host_task` let the host delete a task of its own (a command worker found stuck) in one hold of the registry's lock and of the watchdog's, and wait until no core runs it, instead of calling `vTaskDelete` itself. See [Recycling a stuck task](docs/INTEGRATION.md#recycling-a-stuck-task).

### Syscalls

- `wifi_init_sta` brings the radio up in station mode: it initializes WiFi if it is not initialized, sets station mode if no mode is set, then starts it. A failing step makes it return -1 instead of 0 with a radio that is not up.
- `ble_scan` returns `-ETIMEDOUT` and sets `*count` to 0 when the BLE stack never reports the end of the scan; the discovery is cancelled.
- `ap_stop` returns -1 when the switch back to station mode fails; the access point is then still up.
- `promisc_start` returns -1 when the receive callback or promiscuous mode is refused (nothing is captured then).
- `modem_at`, `modem_signal` and `modem_sms_send` never write past the buffer the module gives them. `modem_at` cuts the answer to `resp_len - 1` bytes, always ends it with a NUL, and refuses (-1) a NULL `cmd`, a NULL `resp` and a zero `resp_len`. Each of the three keeps a buffer of `CONFIG_ESP_MODEM_C_API_STR_MAX` bytes on the stack of the module's task, so a GPRS build now stops with an error when that option is above 256 (the default is 128).
- `modem_sms_send` stops when the modem refuses text mode. It refuses (-1), before the modem is addressed, a number that is empty, longer than 20 characters or not an optional `+` followed by digits only, and a text of more than 160 bytes (a multi-byte character counts for all of its bytes) or that holds Ctrl-Z or ESC.
- `nvs_set`, `nvs_get` and `nvs_del` store in an NVS namespace named after the module that owns the calling task, wherever the call is made from: the module's own task (`espm_init` included), a command handler, or a task made with `task_create` at any depth. A module finds the same values from all of them, and two modules never share a namespace. A call from a task that belongs to no module (a task of the firmware itself) returns -1 and opens nothing. A value that an earlier build stored from a command handler or from a child task sits in a namespace named after that task, and nothing moves it. The three calls run as calls that cannot be interrupted and return -1 for a module that has been taken down.
- `USB_ERR_BUSY` (-8) is defined in `espm_module.h` with the other `USB_ERR_*` codes. It means momentarily unavailable: the call did nothing, so call again later. `usb_hid_send` returns it when the HID endpoint is full or not ready, and no other call does, `usb_raw_mode` included: that one returns `USB_ERR_ALREADY` once `usb_dev_start()` has installed the USB stack, so set the raw mode before it.

### Tests, licence

- Host test suites that need no board and no ESP-IDF: `test_host/run.sh` (syscall wrappers, hardware guards and the ABI shape guard), `test_host/loader/run.sh` (ELF validation and loading) and `test_host/tasks/run.sh` (child tasks and the watchdog). The comparison of the headers with a copy kept elsewhere runs only when `ESPM_VENDORED_DIR` is set. See [CONTRIBUTING.md](CONTRIBUTING.md).
- The `#include` lines of the public headers are checked against a recorded list, every header must compile on its own, and a module that includes only `espm.h` must get `bool`, `size_t` and the fixed-width integer types. Removing an include from a public header breaks the modules that rely on it, so it is a change for a major version.
- Every source file carries `SPDX-License-Identifier: MIT`.

### Known limits

- A module is native machine code that runs in the firmware's address space. The syscall table and its pin and bus guards are the supported interface; ESPM does not sandbox a signed module. The signature is what keeps unsigned code out (see [SECURITY.md](SECURITY.md)).
- The NVS store of a module is a namespace of the default NVS partition, named after the module. It is not a way to keep one module's data from another: a module is native code in the firmware's address space. Its values are lost when the partition is erased, renaming a module leaves its values under the old name, and a module named `espm` or `espilon-cfg` reads and writes the namespace of that name, which ESPM's persistence and Espilon-Firmware's runtime configuration use. Give a module another name.
- A syscall is called from a task, never from an interrupt service routine (ISR) or another interrupt context. Several syscalls take FreeRTOS locks or wait, which FreeRTOS does not allow there, and ESPM does not refuse such a call: what it does is undefined.
- At most 16 child tasks (made with `task_create`) are alive at any time, all loaded modules together. A module that spawns tasks repeatedly must check the return value of `task_create` and handle -1.
- Modules saved with `ESPM_PERSIST_ENABLE` are loaded again at every boot, and ESPM keeps no record of earlier failures: a module that takes the device down while loading will do it again on the next boot.
- The I2C slave is built on the legacy ESP-IDF I2C driver, which does not report dropped bytes; see the comment above `i2c_slave_init` in `espm_module.h`. It was checked against a model of the driver, not on silicon.
- `modem_sms_send` returns 0 when the modem answers OK to the message text. That is acceptance by the modem, not delivery.
- `store`, `certs` and `buffer` (`ESPM_STORE_ENABLE`) are experimental; see [Experimental: store, certs and buffer](docs/INTEGRATION.md#experimental-store-certs-and-buffer).
- Stopping a module while one of its tasks is inside a modem or NVS call: `mod_stop` is refused as busy and the request is kept: the stop is carried out when the task leaves the call. If the call never returns, the module stays loaded and listed for 300 seconds; after that a module loaded with a watchdog is killed by it, and a module loaded without one stays until a new `mod_stop` arrives. Modules that send long modem commands at the same time can outlast the 300 second protection. See [Known limitations](docs/ESPM.md#known-limitations).
- On a chip with two cores, a task of a module that faults at the very instant a forced stop deletes it can make the board restart. This has not been observed.
- A module that is taken down while its INIT is running, and whose INIT still reaches its end, can wake the load that took its place in the module table in the meantime: that load is reported before its own INIT has ended, and the commands that INIT registers can be missing at first. An INIT that lasts more than 5 seconds is not cut and is no longer waited for. See [Known limitations](docs/ESPM.md#known-limitations).
- When module code faults on a task that ESPM does not follow, ESPM ends that task: if it is a task that the whole firmware shares (the `esp_timer` task, the NimBLE host task, the TinyUSB task), the service it provided stops. For such a task ESPM has only a name that the fault handler noted, so on a chip with two cores it can take down a module that did not fault. No call of the syscall table hands a function of a module to those tasks, so this is not known to be reachable from a module as shipped. See [Known limitations](docs/ESPM.md#known-limitations).
