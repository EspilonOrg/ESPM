/* SPDX-License-Identifier: MIT */
/*
 * ESPM - RISC-V Relocation Handler
 *
 * Only compiled on RISC-V targets (CMakeLists selects this file).
 */
#include "espm_reloc.h"
#include <string.h>

/* Not in espm_types.h (a header change would need the vendored copy resynced). */
#ifndef R_RISCV_JAL
#define R_RISCV_JAL 17
#endif

/* An instruction sits at a 2-byte boundary when compressed ones precede it, so
 * a 32-bit word is read and written byte-wise through memcpy, never through a
 * uint32_t pointer. */
static inline uint32_t rd32(const void *p) { uint32_t v; memcpy(&v, p, sizeof v); return v; }
static inline void wr32(void *p, uint32_t v) { memcpy(p, &v, sizeof v); }
static inline uint16_t rd16(const void *p) { uint16_t v; memcpy(&v, p, sizeof v); return v; }
static inline void wr16(void *p, uint16_t v) { memcpy(p, &v, sizeof v); }

int espm_reloc_apply(void *target, int rtype, uint32_t sym_addr, int32_t addend)
{
    uint8_t *t = (uint8_t *)target;
    uint32_t val = sym_addr + (uint32_t)addend;

    switch (rtype) {
    case R_RISCV_32:
        wr32(t, rd32(t) + val);
        return 0;

    case R_RISCV_HI20:
        /* Upper 20 bits into U-type instruction */
        wr32(t, (rd32(t) & 0xFFF) | ((val + 0x800) & 0xFFFFF000));
        return 0;

    case R_RISCV_LO12_I:
        /* Lower 12 bits into I-type instruction (imm[11:0] at bits[31:20]) */
        wr32(t, (rd32(t) & 0x000FFFFF) | ((val & 0xFFF) << 20));
        return 0;

    case R_RISCV_LO12_S: {
        /* Lower 12 bits split into S-type instruction:
         *   imm[11:5] at bits[31:25], imm[4:0] at bits[11:7] */
        uint32_t imm = val & 0xFFF;
        wr32(t, (rd32(t) & 0x01FFF07F)
              | ((imm & 0xFE0) << 20)   /* imm[11:5] -> bits[31:25] */
              | ((imm & 0x01F) << 7));   /* imm[4:0]  -> bits[11:7]  */
        return 0;
    }

    case R_RISCV_CALL: {
        /*
         * Paired AUIPC+JALR for function calls beyond ±2 MB.
         * The linker emits this pair; we patch both instructions.
         *   PC-relative offset = val - PC (PC = sym_addr of the AUIPC)
         * Here val = call target address, addend typically 0.
         * We compute the offset relative to the AUIPC instruction address.
         */
        uint32_t pc   = (uint32_t)(uintptr_t)target;
        int32_t  off  = (int32_t)(val - pc);
        /* Upper 20 bits (with rounding) into AUIPC */
        uint32_t hi20 = (uint32_t)(((uint32_t)off + 0x800u) & 0xFFFFF000u);
        /* Lower 12 bits into JALR imm[11:0] at bits[31:20] */
        uint32_t lo12 = (uint32_t)((uint32_t)off - hi20) & 0xFFFu;
        uint8_t *jalr = t + 4;                   /* adjacent JALR instruction */
        wr32(t,    (rd32(t)    & 0x00000FFFu) | hi20);
        wr32(jalr, (rd32(jalr) & 0x000FFFFFu) | (lo12 << 20));
        return 0;
    }

    case R_RISCV_BRANCH: {
        /*
         * B-type branch instruction - PC-relative ±4 KB.
         * Encodes a 13-bit signed offset (bit 0 implicit zero):
         *   imm[12|10:5] in bits[31:25], imm[4:1|11] in bits[11:7].
         * Range: -4096 .. +4094 (even only; bit 0 always 0 in RISC-V).
         */
        uint32_t pc  = (uint32_t)(uintptr_t)target;
        int32_t  off = (int32_t)(val - pc);
        if (off < -4096 || off > 4094 || (off & 1)) {
            return -1;   /* offset out of ±4 KB B-type range */
        }
        /* Encode B-type immediate */
        uint32_t imm12 = (uint32_t)((off >> 12) & 0x1) << 31;
        uint32_t imm11 = (uint32_t)((off >> 11) & 0x1) << 7;
        uint32_t imm10_5 = (uint32_t)((off >> 5) & 0x3F) << 25;
        uint32_t imm4_1  = (uint32_t)((off >> 1) & 0xF)  << 8;
        wr32(t, (rd32(t) & 0x01FFF07Fu) | imm12 | imm11 | imm10_5 | imm4_1);
        return 0;
    }

    case R_RISCV_CALL_PLT:
        /* Same encoding as R_RISCV_CALL - PLT indirection not used in .o files */
        {
            uint32_t pc   = (uint32_t)(uintptr_t)target;
            int32_t  off  = (int32_t)(val - pc);
            uint32_t hi20 = (uint32_t)(((uint32_t)off + 0x800u) & 0xFFFFF000u);
            uint32_t lo12 = (uint32_t)((uint32_t)off - hi20) & 0xFFFu;
            uint8_t *jalr = t + 4;
            wr32(t,    (rd32(t)    & 0x00000FFFu) | hi20);
            wr32(jalr, (rd32(jalr) & 0x000FFFFFu) | (lo12 << 20));
            return 0;
        }

    case R_RISCV_RVC_BRANCH: {
        /*
         * 16-bit compressed branch: C.BEQZ / C.BNEZ
         * PC-relative offset ±256 B (9-bit signed, bit 0 implicit zero).
         * Range: -256 .. +254 (even only).
         * Immediate layout in a CB-type instruction:
         *   [15:13]=funct3 [12]=imm[8] [11:10]=imm[4:3]
         *   [6:5]=imm[7:6] [4:3]=imm[2:1] [2]=imm[5] [1:0]=op
         */
                uint32_t  pc  = (uint32_t)(uintptr_t)target;
        int32_t   off = (int32_t)(val - pc);
        if (off < -256 || off > 254 || (off & 1)) {
            return -1;   /* offset out of ±256 B RVC_BRANCH range */
        }
        uint16_t  ins = rd16(t) & 0xE383u;   /* keep opcode + funct3, clear imm */
        ins |= (uint16_t)(((off >> 8) & 0x1) << 12);
        ins |= (uint16_t)(((off >> 3) & 0x3) << 10);
        ins |= (uint16_t)(((off >> 6) & 0x3) <<  5);
        ins |= (uint16_t)(((off >> 1) & 0x3) <<  3);
        ins |= (uint16_t)(((off >> 5) & 0x1) <<  2);
        wr16(t, ins);
        return 0;
    }

    case R_RISCV_RVC_JUMP: {
        /*
         * 16-bit compressed jump: C.J
         * PC-relative offset ±2 KB (11-bit signed, bit 0 implicit zero).
         * Range: -2048 .. +2046 (even only).
         * Immediate layout (CJ-type):
         *   [15:13]=funct3 [12]=imm[11] [11]=imm[4] [10:9]=imm[9:8]
         *   [8]=imm[10] [7]=imm[6] [6]=imm[7] [5:3]=imm[3:1] [2]=imm[5] [1:0]=op
         */
                uint32_t  pc  = (uint32_t)(uintptr_t)target;
        int32_t   off = (int32_t)(val - pc);
        if (off < -2048 || off > 2046 || (off & 1)) {
            return -1;   /* offset out of ±2 KB RVC_JUMP range */
        }
        uint16_t  ins = rd16(t) & 0xE003u;   /* keep opcode + funct3 */
        ins |= (uint16_t)(((off >> 11) & 0x1) << 12);
        ins |= (uint16_t)(((off >>  4) & 0x1) << 11);
        ins |= (uint16_t)(((off >>  8) & 0x3) <<  9);
        ins |= (uint16_t)(((off >> 10) & 0x1) <<  8);
        ins |= (uint16_t)(((off >>  6) & 0x1) <<  7);
        ins |= (uint16_t)(((off >>  7) & 0x1) <<  6);
        ins |= (uint16_t)(((off >>  1) & 0x7) <<  3);
        ins |= (uint16_t)(((off >>  5) & 0x1) <<  2);
        wr16(t, ins);
        return 0;
    }

    case R_RISCV_JAL: {
        /*
         * J-type "jal rd, label": PC-relative +-1 MiB, bit 0 implicit zero.
         * Left open by an assembler/linker pass that did not close it, e.g. a
         * module built without -mno-relax.
         * imm[20|10:1|11|19:12] in bits[31:12]; rd and opcode are kept.
         * Range: -1048576 .. +1048574 (even only). Refused, not truncated.
         */
        uint32_t pc  = (uint32_t)(uintptr_t)target;
        int32_t  off = (int32_t)(val - pc);
        if (off < -0x100000 || off > 0xFFFFE || (off & 1)) {
            return -1;   /* offset out of +-1 MiB J-type range, or odd */
        }
        uint32_t u = (uint32_t)off;
        uint32_t imm = (((u >> 20) & 0x1u)   << 31)
                     | (((u >>  1) & 0x3FFu) << 21)
                     | (((u >> 11) & 0x1u)   << 20)
                     | (((u >> 12) & 0xFFu)  << 12);
        wr32(t, (rd32(t) & 0xFFFu) | imm);
        return 0;
    }

    case R_RISCV_RELAX:
        /* Linker relaxation hint - no instruction patch needed */
        return 0;

    case R_RISCV_NONE:
        return 0;

    default:
        return -1;
    }
}

