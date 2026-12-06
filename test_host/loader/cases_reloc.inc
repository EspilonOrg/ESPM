/* SPDX-License-Identifier: MIT */
/*
 * Group "reloc": the relocation engine itself. Xtensa only: IRAM and data RAM
 * on the ESP32 / ESP32-S3 take 32-bit accesses at 4-byte alignment only, so a
 * 32-bit patch at an odd address is a fault in the loader task, not a
 * relocation (found again by a fuzzer). RISC-V is left alone:
 * compressed instructions make a 32-bit word at 2 mod 4 legitimate there.
 */
#ifndef CONFIG_IDF_TARGET_ARCH_RISCV

CASE(xtensa_reloc_unaligned) {
    base(MACH);
    RELA(0)->r_offset = 2; RELA(0)->r_info = (1u << 8) | R32; RELA(0)->r_addend = 0;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "an R_XTENSA_32 at .text+2 was applied");
    return 0;
}

CASE(xtensa_reloc_aligned_ok) {
    base(MACH);
    RELA(0)->r_offset = 4; RELA(0)->r_info = (1u << 8) | R32; RELA(0)->r_addend = 0;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "an aligned R_XTENSA_32 was refused, rc=%d", rc);
    return 0;
}

/* A SLOT0_OP sits on a 2- or 3-byte instruction (j, bnei, beqz.n), so a function
 * may end on one: 3 bytes are left from its offset to the end of the section.
 * Nothing is written for it, and the section is still wholly inside the block. */
CASE(xtensa_slot0_op_on_the_last_three_bytes_loads) {
    base(MACH);
    RELA(0)->r_offset = 13; RELA(0)->r_info = (1u << 8) | R_XTENSA_SLOT0_OP; RELA(0)->r_addend = 0;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "a SLOT0_OP on the last 3 bytes of .text was refused, rc=%d", rc);
    return 0;
}

/* The engine leaves a SLOT0_OP operand as the assembler wrote it. That is right
 * inside one section; a symbol of another section means a direct call that was
 * never resolved (a module built without -mlongcalls). */
CASE(xtensa_slot0_op_to_another_section_refused) {
    base(MACH);
    sym(S_FOO, GLOBAL(STT_OBJECT), I_DATA, 0, 4);
    RELA(0)->r_offset = 4; RELA(0)->r_info = (2u << 8) | R_XTENSA_SLOT0_OP; RELA(0)->r_addend = 0;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a SLOT0_OP aimed at another section was accepted");
    return 0;
}

CASE(xtensa_slot0_op_inside_its_section_loads) {
    base(MACH);
    RELA(0)->r_offset = 4; RELA(0)->r_info = (1u << 8) | R_XTENSA_SLOT0_OP; RELA(0)->r_addend = 0;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "a SLOT0_OP inside its own section was refused, rc=%d", rc);
    return 0;
}

#endif

/* A chip that cannot execute from PSRAM must refuse a module that does not fit
 * the executable heap, not place it in memory it cannot run from. (The S3,
 * which can, has its own build of the loader and is not modelled here.) */
CASE(load_exec_heap_full_refused_not_placed_in_psram) {
    base(MACH);
    g_exec_exhausted = true; g_psram_present = true;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == ESPM_ERR_ALLOC, "a module was placed in PSRAM on a chip that cannot run it, rc=%d", rc);
    return 0;
}

#ifdef CONFIG_IDF_TARGET_ARCH_RISCV
/* Compressed instructions put a 32-bit word at 2 mod 4. The patch must be right
 * there (and, run under UBSan, must not be a misaligned uint32_t access). */
CASE(riscv_reloc_word_at_2_mod_4) {
    base(MACH);
    RELA(0)->r_offset = 2; RELA(0)->r_info = (1u << 8) | R_RISCV_32; RELA(0)->r_addend = 0x10;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "an R_RISCV_32 at .text+2 was refused, rc=%d", rc);
    uint32_t got; memcpy(&got, (uint8_t *)m.text + 2, 4);
    EXPECT(got == (uint32_t)(uintptr_t)m.entry + 0x10, "patched word 0x%08x, wanted 0x%08x",
           got, (uint32_t)(uintptr_t)m.entry + 0x10);
    return 0;
}

/* A function may end on a 2-byte instruction carrying a RELAX hint. */
CASE(riscv_relax_on_the_last_two_bytes_loads) {
    base(MACH);
    RELA(0)->r_offset = 14; RELA(0)->r_info = (0u << 8) | R_RISCV_RELAX; RELA(0)->r_addend = 0;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "a RELAX hint on the last 2 bytes of .text was refused, rc=%d", rc);
    return 0;
}

/* R_RISCV_JAL (type 17): a J-type "jal rd, label" the assembler could not close,
 * which is what a module built WITHOUT -mno-relax carries. imm[20|10:1|11|19:12]
 * sits in bits[31:12]; reach is +-1 MiB, bit 0 is not encoded. Out of reach or odd
 * is an error: a truncated offset is a jump to the wrong place. */
#ifndef R_RISCV_JAL
#define R_RISCV_JAL 17
#endif

/* Independent encoder, written from the ISA table, not copied from the engine. */
static uint32_t jal_word(uint32_t base_word, int32_t off)
{
    uint32_t u = (uint32_t)off;
    return (base_word & 0xFFFu)
         | (((u >> 20) & 1u) << 31) | (((u >> 1) & 0x3FFu) << 21)
         | (((u >> 11) & 1u) << 20) | (((u >> 12) & 0xFFu) << 12);
}

/* Through the loader: "jal x0, ." at .text+4 aimed at module_entry (.text+0) + addend.
 * offset = addend - 4. Known encodings: j .+12 = 0x00c0006f, j .-4 = 0xffdff06f. */
CASE(riscv_jal_forward_through_loader) {
    base(MACH);
    uint32_t ins = 0x6f; memcpy(E + 0x100 + 4, &ins, 4);
    RELA(0)->r_offset = 4; RELA(0)->r_info = (1u << 8) | R_RISCV_JAL; RELA(0)->r_addend = 16;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "an R_RISCV_JAL (+12) was refused, rc=%d", rc);
    uint32_t got; memcpy(&got, (uint8_t *)m.text + 4, 4);
    EXPECT(got == 0x00c0006fu, "patched word 0x%08x, wanted 0x00c0006f", got);
    return 0;
}

CASE(riscv_jal_backward_keeps_rd_through_loader) {
    base(MACH);
    uint32_t ins = 0xef;                       /* jal ra, . */
    memcpy(E + 0x100 + 4, &ins, 4);
    RELA(0)->r_offset = 4; RELA(0)->r_info = (1u << 8) | R_RISCV_JAL; RELA(0)->r_addend = 0;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "an R_RISCV_JAL (-4) was refused, rc=%d", rc);
    uint32_t got; memcpy(&got, (uint8_t *)m.text + 4, 4);
    EXPECT(got == 0xffdff0efu, "patched word 0x%08x, wanted 0xffdff0ef (rd=ra kept)", got);
    return 0;
}

/* Through the loader, an odd target: the module must NOT load. */
CASE(riscv_jal_odd_refused_through_loader) {
    base(MACH);
    uint32_t ins = 0x6f; memcpy(E + 0x100 + 4, &ins, 4);
    RELA(0)->r_offset = 4; RELA(0)->r_info = (1u << 8) | R_RISCV_JAL; RELA(0)->r_addend = 5;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_TEXT, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "an R_RISCV_JAL with an odd offset was loaded");
    return 0;
}

/* The engine alone: reach limits, and a refused call leaves the word untouched. */
static int jal_try(int32_t off, uint32_t *word_after)
{
    uint8_t buf[8] __attribute__((aligned(4))) = {0x6f, 0, 0, 0};
    uint32_t sym = (uint32_t)(uintptr_t)buf + (uint32_t)off;
    int rc = espm_reloc_apply(buf, R_RISCV_JAL, sym, 0);
    memcpy(word_after, buf, 4);
    return rc;
}

CASE(riscv_jal_reach_limits) {
    static const struct { int32_t off; int ok; } t[] = {
        { 0, 1 }, { 2, 1 }, { -2, 1 }, { 2046, 1 }, { 2048, 1 }, { 4094, 1 }, { 0x7FFFE, 1 },
        { 0xFFFFE, 1 },  { -0x100000, 1 },          /* +1048574 and -1048576: the two ends */
        { 0x100000, 0 }, { -0x100002, 0 },          /* one step past each end */
        { 0x7FFFFFFE, 0 }, { (int32_t)0x80000000, 0 },
        { 1, 0 }, { -1, 0 }, { 3, 0 }, { 0xFFFFF, 0 },
    };
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++) {
        uint32_t w; int rc = jal_try(t[i].off, &w);
        if (t[i].ok) {
            EXPECT(rc == 0, "off %d refused, rc=%d", t[i].off, rc);
            EXPECT(w == jal_word(0x6f, t[i].off), "off %d: word 0x%08x, wanted 0x%08x",
                   t[i].off, w, jal_word(0x6f, t[i].off));
        } else {
            EXPECT(rc < 0, "off %d accepted (rc=%d), word 0x%08x", t[i].off, rc, w);
            EXPECT(w == 0x6f, "off %d refused but the word was changed to 0x%08x", t[i].off, w);
        }
    }
    return 0;
}

/* rd = x31 sets bit 11 (rd[4]): a mask that keeps only bits[10:0] loses it.
 * "jal x31, ." = 0x00000fef; "jal x31, .+12" = 0x00c00fef, hard-coded. */
CASE(riscv_jal_keeps_rd_x31) {
    uint8_t buf[8] __attribute__((aligned(4))) = {0xef, 0x0f, 0x00, 0x00};
    uint32_t before; memcpy(&before, buf, 4);
    EXPECT(before == 0x00000fefu, "fixture word 0x%08x, wanted 0x00000fef", before);
    uint32_t sym = (uint32_t)(uintptr_t)buf + 12u;
    int rc = espm_reloc_apply(buf, R_RISCV_JAL, sym, 0);
    EXPECT(rc == 0, "jal x31 refused, rc=%d", rc);
    uint32_t w; memcpy(&w, buf, 4);
    EXPECT(w == 0x00c00fefu, "jal x31 patched to 0x%08x, wanted 0x00c00fef (rd lost?)", w);
    return 0;
}

CASE(riscv_jal_at_2_mod_4) {                      /* after a compressed instruction */
    uint8_t buf[12] __attribute__((aligned(4))) = {0, 0, 0x6f, 0, 0, 0};
    uint32_t sym = (uint32_t)(uintptr_t)(buf + 2) + 0x400u;
    int rc = espm_reloc_apply(buf + 2, R_RISCV_JAL, sym, 0);
    EXPECT(rc == 0, "an R_RISCV_JAL at 2 mod 4 was refused, rc=%d", rc);
    uint32_t w; memcpy(&w, buf + 2, 4);
    EXPECT(w == jal_word(0x6f, 0x400), "word 0x%08x, wanted 0x%08x", w, jal_word(0x6f, 0x400));
    return 0;
}
#endif
