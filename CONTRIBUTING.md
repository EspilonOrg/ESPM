# Contributing to ESPM

ESPM is the module SDK of Espilon-Firmware: the ELF loader, the module registry, the syscall table `espm_sys_t` and the headers that modules are compiled against. It is MIT licensed, and so is every contribution: a new source file starts with `SPDX-License-Identifier: MIT`, in the comment style of its language.

Do not report a security problem in an issue or a pull request: see [SECURITY.md](SECURITY.md).

## What is where

| Path | Content |
|---|---|
| `include/` | Public headers. `espm.h` is what a module includes; `espm_module.h` holds `espm_sys_t`, the module ABI; the others are for the firmware that embeds ESPM |
| `src/` | Loader, validator, relocators, registry, watchdog, panic handler, syscall wrappers and hardware guards. Private: not an API |
| `test_host/` | Host test suites, see below |
| `docs/` | Reference documentation, starting with [docs/ESPM.md](docs/ESPM.md) |
| `Kconfig`, `CMakeLists.txt`, `idf_component.yml` | The ESP-IDF component |

## Build

ESPM has no build of its own: it is an ESP-IDF component, compiled as part of a firmware project (Espilon-Firmware includes it as a git submodule in `components/espm`). To build it, build such a project for every chip your change can affect. On RISC-V chips, panic isolation (a faulting module is stopped without rebooting the device) needs an ESP-IDF patch that Espilon-Firmware ships as `patches/riscv-vectors-espm-panic.patch`.

### Build a module against your changes

To check that a change leaves the module toolchain working, compile a module against your copy of the headers. The ESP-IDF toolchains have to be in `PATH`. `module.c` is any module that includes `espm.h`, for example the one at the top of the [README](README.md). Run these from the root of the repository.

```bash
# Xtensa (ESP32, ESP32-S3)
xtensa-esp32-elf-gcc -c -Os -fno-common -mlongcalls -mtext-section-literals -I include module.c -o module.o

# RISC-V (ESP32-C3, ESP32-C6)
riscv32-esp-elf-gcc -c -Os -fno-common -march=rv32imc -mabi=ilp32 -I include module.c -o module.o
```

## Run the tests

The suites run on the host with fake drivers. They need `bash`, `gcc` (with AddressSanitizer) and `python3`; no board and no ESP-IDF. `gcc -m32` is optional: without it the 32-bit ABI check is skipped. They do not replace a test on a board.

```bash
cd test_host
./run.sh                                  # about a minute; the last line is "run.sh rc=0"
ESPM_VENDORED_DIR=../include ./run.sh     # the same, with the comparison against a copy of the headers (see below)
cd loader && bash ./run.sh                # ELF validation and loading; every "#" line ends "0 failed"
cd ../tasks && ./run.sh                   # child tasks, watchdog, core bound; ends "0 failed"
cd ../abi && bash ./run.sh                # shape of espm_sys_t (run.sh runs it as well)
bash ./includes.sh                        # include lines of the public headers (run.sh runs it as well)
```

`run.sh` can also compare the headers in `include/` with a copy kept elsewhere: every header present on both sides must be byte-identical. That copy is the one the module build tool of the Espilon operator server vendors, which is not public yet. The comparison runs only when `ESPM_VENDORED_DIR` names the directory that holds the copy. Without the variable, `run.sh` prints `SKIP vendored copy: ESPM_VENDORED_DIR is not set` and goes on, and the skip does not change its return code. A directory that is named but does not exist is a failure (`FAIL vendored header directory not found`), so that a typo does not switch the check off. If you have no such copy but want to see the check run, name this repository's own headers, as in the second command above: the comparison is then true by construction.

`run.sh` compiles, for each chip, the syscall wrappers of `src/espm_syscall.c` against fake drivers. It cuts them out of the file between `<NAME>-CORE-BEGIN` and `<NAME>-CORE-END` comments and compiles them verbatim, so keep those markers when you edit a wrapper, and keep each block self-contained.

A fix comes with a test that fails without it. `loader/run.sh` and `tasks/run.sh` take `ESPM_SRC` and `ESPM_INC` to run against another copy of the sources, which is how you show that your test fails on the old code. From the root of the repository:

```bash
mkdir -p /tmp/old && git archive <old-commit> src include | tar -x -C /tmp/old
cd test_host/tasks && ESPM_SRC=/tmp/old/src ESPM_INC=/tmp/old/include ./run.sh
```

Run on the sources from before a fix, the cases that came with the fix fail, their names are printed, and the script exits with a non-zero code. (`loader/run.sh` takes the same two variables; run it with `bash ./run.sh`.)

## The ABI rule

`espm_sys_t` in `include/espm_module.h` is the contract between the firmware and every module ever built: a module calls `sys->name(...)` through a fixed offset in that table. So:

- Never insert, remove, retype or reorder a member. A new syscall goes at the end of the struct, after the last member.
- Any change to the shape of the table bumps `ESPM_API_VERSION` in the same commit. The counter numbers the shape of the table, not releases, and it is separate from `ESPM_VERSION`.
- The loader refuses a module whose `espm_required_api` is higher than the firmware's `ESPM_API_VERSION`. It cannot tell two different shapes that carry the same number apart, which is why the bump is not optional.
- `test_host/abi/` enforces the rule. It prints the layout of `espm_sys_t` and compares it with `test_host/abi/espm_sys_t.golden`. An identical layout passes. A table that grew only at the end, with a higher `ESPM_API_VERSION` than the golden records, passes with a reminder to re-record the golden. Anything else fails and names the first member that differs.
- After a deliberate append and bump, re-record the golden in the same commit:

```bash
cd test_host/abi
ESPM_ABI_RECORD=1 bash ./run.sh
```

- The `#include` lines of the public headers are part of the contract as well: modules rely on `espm.h` providing `<stdint.h>`, `<stddef.h>` and `<stdbool.h>`. Add includes when you need them; do not remove any. `test_host/abi/includes.sh`, which `run.sh` runs, enforces it with three checks: the include lines of every header in `include/` are the ones recorded in `test_host/abi/includes.golden`; every header compiles on its own; and a module that includes only `espm.h` has `bool`, `size_t` and the fixed-width integer types. After you add an include on purpose, re-record the list in the same commit and read the diff of `includes.golden`:

```bash
cd test_host/abi
ESPM_INCLUDES_RECORD=1 bash ./includes.sh
```

## Propose a change

1. For significant work, open an issue first, so that nobody builds the same thing twice.
2. Fork the repository and work on a branch, one subject per commit.
3. Write commit messages as [Conventional Commits](https://www.conventionalcommits.org/): `type(scope): subject`, a subject of at most 72 characters, in the imperative. The types in use are `fix`, `feat`, `docs`, `test`, `refactor` and `chore`; the usual scopes are `espm`, `loader`, `registry`, `syscall`, `abi` and `ci`.
4. Run the host suites before you push. A fix comes with a test that fails without it.
5. A change to the loader, the relocators, panic isolation or the watchdog must also be tried on hardware: at least one Xtensa board (ESP32 or ESP32-S3) and one RISC-V board (ESP32-C3 or ESP32-C6). Say in the pull request what you ran and on which board.
6. A change to `espm_sys_t` follows the ABI rule above. Say so in the description.
7. When behaviour changes, change `docs/ESPM.md` and `CHANGELOG.md` in the same pull request.

## Compatibility

Removing or altering a public symbol, a public header or the `#include` lines of a public header breaks the firmware and the modules that use it, and is only done in a major version. Adding a symbol does not.
