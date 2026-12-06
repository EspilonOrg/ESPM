/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Xtensa Relocation Handler
 *
 * Only compiled on Xtensa targets (CMakeLists selects this file).
 */
#include "espm_reloc.h"

int espm_reloc_apply(void *target, int rtype, uint32_t sym_addr, int32_t addend)
{
    switch (rtype) {
    case R_XTENSA_32:
        /* IRAM and data RAM on the ESP32 / ESP32-S3 take 32-bit accesses at
         * 4-byte alignment only: a patch at an odd address is a fault in the
         * loader task, outside any module, not a relocation. Literals and
         * aligned data words are 4-aligned; refuse anything else. */
        if ((uintptr_t)target & 3u) return -1;
        *(uint32_t *)target += sym_addr + addend;
        return 0;

    case R_XTENSA_SLOT0_OP:
        /*
         * Nothing to patch: with -mlongcalls and -mtext-section-literals a
         * cross-section call goes through a literal, which carries
         * R_XTENSA_32 (patched above), and the SLOT0_OP that remains is an
         * operand PC-relative inside its own section. The loader refuses a
         * SLOT0_OP whose symbol is in another section, because this engine
         * would leave that operand wrong.
         */
        return 0;

    case R_XTENSA_ASM_EXPAND:
    case R_XTENSA_NONE:
        return 0;

    default:
        return -1;
    }
}

