# Module signing

In short: each board holds a 32-byte master key. HKDF-SHA256 derives from it, among others, a `signing_key` (info `espm-sign`) that verifies the HMAC-SHA256 of every module before it runs, and a `config_key` for the stored config. ESPM keeps only the derived signing key; the firmware that calls `espm_verify_init` must erase its copy of the master key. The master key never leaves the board. The full hierarchy follows in the firmware page linked below.

This page covers what belongs to ESPM: how a module is signed and verified. The key hierarchy, the transport encryption, the handshake, the factory provisioning and the key and memory hygiene of the firmware are described once, in the [Espilon-Firmware `docs/CRYPTO.md`](https://github.com/EspilonOrg/Espilon-Firmware/blob/main/docs/CRYPTO.md).

In one line: the signing key is `HKDF-SHA256(master_key, no salt, info "espm-sign")`, derived from the board's master key.

## How a module is verified

Algorithm: **HMAC-SHA256**

Before relocation, ESPM verifies:

```
HMAC-SHA256(signing_key, module_elf_bytes) == the 32 bytes in front of the ELF
```

The signature is prepended during the signing step. Espilon's operator server, C3PO, does it; it is not public yet, so see the manual recipe in [INTEGRATION.md](INTEGRATION.md#signing-and-delivery). Any modification to the ELF binary after signing causes verification failure and the module is rejected. The comparison takes constant time. The signature covers the ELF bytes only: the module name, the core and the watchdog timeout are not signed, and there is no expiry or revocation (see [SECURITY.md](../SECURITY.md)).

ESPM keeps the derived signing key from `espm_verify_init()` until `espm_verify_deinit()`; after that, every load with verification on is refused. If `espm_verify_init()` fails, the firmware only logs a warning, and every load with verification on is then refused.

## Memory hygiene

Module code and data are zeroed before they are freed (unload, and a load that fails): `espm_loader.c`, `espm_unload()` and the failure path of `espm_load()`. Modules are not stored in flash by default; the `persist` argument of `mod_load` (`espm_persist.c`, NVS namespace `espm`) is the opt-in exception.
