/* SPDX-License-Identifier: MIT */
/*
 * Host regression tests for the ESPM ELF validator and loader.
 *
 * Compiles the REAL espm_validate.c, espm_loader.c and espm_reloc_*.c (nothing
 * is copied) against a model of the heap, and feeds them hand-built ELF
 * images. One case per finding; each case must fail on the code that had the
 * defect and pass on the fix. Build and run with ./run.sh.
 *
 * Host adaptations, all outside the files under test:
 *  - size_t is 32 bits while they are compiled: the device is ILP32 and the
 *    wrap-arounds only exist there (-m32 is not available on every host).
 *  - the two asm statements of sync_icache() are erased by two macros scoped
 *    to the inclusion of espm_loader.c.
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <inttypes.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#define size_t uint32_t
#define TAG TAG_validate
#include "espm_validate.c"
#undef TAG
#define __asm__
#define volatile(...)
#include "espm_loader.c"
#undef volatile
#undef __asm__
#define TAG TAG_reloc
#ifdef CONFIG_IDF_TARGET_ARCH_RISCV
#include "espm_reloc_riscv.c"
#else
#include "espm_reloc_xtensa.c"
#endif
#undef TAG
#undef size_t

#include "harness.h"

/* Case groups, one file each. run.sh defines CASES_<GROUP> for the groups it
 * was asked for (all of them present by default). */
#ifdef CASES_LAYOUT
#include "cases_layout.inc"
#endif
#ifdef CASES_ELF
#include "cases_elf.inc"
#endif
#ifdef CASES_REQAPI
#include "cases_reqapi.inc"
#endif
#ifdef CASES_SYMBOLS
#include "cases_symbols.inc"
#endif
#ifdef CASES_RELA
#include "cases_rela.inc"
#endif
#ifdef CASES_ZERO
#include "cases_zero.inc"
#endif
#ifdef CASES_RELOC
#include "cases_reloc.inc"
#endif
#ifdef CASES_STRTAB
#include "cases_strtab.inc"
#endif
/* "limit" is built apart, with a data limit that is NOT a multiple of 4096 (see run.sh) */
#ifdef CASES_LIMIT
#include "cases_limit.inc"
#endif

int main(int argc, char **argv) { return run_all(argc, argv); }
