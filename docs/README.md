# ESPM Documentation

| Document | Description |
|----------|-------------|
| [WRITING-MODULES.md](WRITING-MODULES.md) | Tutorial: write a module, compile it, four complete examples |
| [ESPM.md](ESPM.md) | Reference: module lifecycle, syscalls, contracts, known limitations, security model |
| [CRYPTO.md](CRYPTO.md) | Module signing and verification (the key hierarchy is in the [Firmware docs](https://github.com/EspilonOrg/Espilon-Firmware/blob/main/docs/CRYPTO.md)) |
| [INTEGRATION.md](INTEGRATION.md) | Chip details, lifecycle, signing and delivery, syscall list, configuration, integration contract |

---

## Chip-specific notes

The notes per chip (what each needs, panic isolation, BLE) are in one place: [Chip details](INTEGRATION.md#chip-details).

---

## Version

ESPM v1.0.0. The module ABI is the `espm_sys_t` syscall table in `espm_module.h`; a module must be built against a matching ESPM version so its syscall layout lines up with the firmware. The check on the board: the module declares the API version it needs (`espm_required_api`), and the loader refuses it when that is above the firmware's `ESPM_API_VERSION` (`required_api > ESPM_API_VERSION` in `src/espm_loader.c`; `ESPM_API_VERSION` is 2 in `include/espm_module.h`). The syscall set covers system, memory, GPIO, UART, I2C, sockets, WiFi (STA/AP/raw 802.11), BLE GATT client, crypto, tasks, NVS, and Management Protocol messaging.
