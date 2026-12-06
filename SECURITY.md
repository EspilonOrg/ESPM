# Security Policy

## Scope

ESPM is the module SDK for the Espilon firmware: the ELF loader, the signature
check that gates it, the module registry, the syscall table with its pin and
bus guards, and the headers that modules are built against. It is research
tooling intended for authorized use only: boards you own or are explicitly
authorized to test.

If you find a vulnerability in ESPM itself, please report it. In scope, for
example: a module that makes the loader read or write outside the memory it was
given, a way to load a module without a valid signature while verification is
on, a syscall guard (the pin guard, which lists the pins a module may not
drive; bus ownership; the refusal of executable allocations (on chips where
ordinary memory cannot run code); task limits) that can be bypassed through the
syscall interface.

## What ESPM does not promise

A module is native machine code that runs in the firmware's address space. The
signature is the gate: with verification on, ESPM loads a blob only if its
HMAC-SHA256 verifies against a key derived from the device master key (see
[docs/CRYPTO.md](docs/CRYPTO.md)). Once a signed module runs, the syscall table
and its guards are the supported interface, not a sandbox: a signed module is
trusted code. Whoever holds the master key can run code on the device, and
protecting that key is the job of the firmware that embeds ESPM.

Four limits follow from this:

- **Verification is the choice of the embedding firmware.** ESPM checks the
  signature when the firmware that embeds it asks for it (`verify` in
  `espm_load_config_t`, true by default) and has given it the board's key. A
  build that turns verification off loads unsigned modules. The release
  configuration of Espilon-Firmware keeps it on.
- **The signature covers the module bytes only.** The module name, the core and
  the watchdog timeout are chosen when the module is loaded and are not signed.
  A signed module stays valid on its board until the master key is replaced:
  there is no expiry and no revocation.
- **The guards are not a barrier on every chip.** In Espilon-Firmware, the
  hardware memory protection is off on ESP32-C3 and ESP32-C6 so that modules can
  run, and on ESP32-S3 module code runs from PSRAM. On those chips the refusal
  of executable allocations does not stop a module from running code from
  memory it allocated itself.
- **Fault containment is partial.** A module that faults inside its own code is
  stopped without resetting the board. A fault that surfaces in firmware code
  resets the board, and a module that never returns is stopped only by its
  watchdog, which is off when the load timeout is `0` (the `mod_load` command of
  Espilon-Firmware accepts that value). On a chip with two cores, a module task
  that faults at the very instant a forced stop deletes it can make the board
  restart; this has not been observed. Module code that runs on a task ESPM does
  not follow is contained less well: a fault there ends that task, which stops a
  service the whole firmware shares if it is one of its system tasks, and ESPM
  can attribute the fault to the wrong module, so that a module that did not
  fault is stopped. The known limits of stopping and of fault handling are
  listed in [docs/ESPM.md](docs/ESPM.md#known-limitations).

## Reporting

Report vulnerabilities by email: **eun0us@espilon.net**

Please do not open a public issue for a vulnerability before it is fixed.

Include:
- Description of the issue
- Steps to reproduce (a module or ELF file that triggers it, if you have one)
- Impact assessment
- The ESPM version (`ESPM_VERSION` in `include/espm_module.h`) and the chip

We aim to respond within 7 days.

## Supported versions

| Version | Supported |
|---|---|
| 1.0.x | yes |
| before 1.0.0 | no (earlier 0.x releases, including 0.2.0 from the retired repository) |

Only the latest 1.0.x release receives fixes.

## Legal

ESPM is for authorized security research only. Using it against a network or
device without authorization is the operator's responsibility. See the
"Scope and authorized use" section of the
[Espilon-Firmware README](https://github.com/EspilonOrg/Espilon-Firmware#scope-and-authorized-use)
and [LICENSE](LICENSE) (MIT) for the terms ESPM ships under.
