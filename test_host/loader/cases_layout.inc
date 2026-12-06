/* SPDX-License-Identifier: MIT */
/*
 * Group "layout": section sizes, alignment and the blocks sections land in.
 * Sizes and alignments that wrap, executable blocks never allocated, a SYMTAB flagged
 * SHF_ALLOC (placed but never counted) and NULL block arithmetic.
 *
 * Every case ends with the canary scan of harness.h: any byte written outside
 * a block the loader was handed fails the case, whatever the loader returned.
 */

/* Control: the harness and the sane path work. */
CASE(baseline) {
    base(MACH);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "a sane module must load, rc=%d", rc);
    EXPECT(m.text && m.data && m.entry, "module handle not filled");
    return 0;
}

/* two NOBITS sections of 0x80000000 bytes. Their sizes add up to 0
 * modulo 2^32, so the data block is 4 bytes, while a relocation aimed at the
 * first one is bounded by its ANNOUNCED size (2 GB) and writes anywhere. */
CASE(nobits_sizes_wrap) {
    base(MACH);
    int b1 = add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, 0x80000000u, 0, 0, 4, 0);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, 0x80000000u, 0, 0, 4, 0);
    RELA(0)->r_offset = 0x80000 - 4; RELA(0)->r_info = R32; RELA(0)->r_addend = 0x41414141;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, b1, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "module whose NOBITS sizes wrap to a 4-byte block was loaded");
    return 0;
}

/* Executable sizes that sum to 0 modulo 2^32, so no executable block
 * is allocated, and the PROGBITS section in the middle is copied to the
 * absolute address V = (what the NOBITS before it adds up to). The test owns V. */
CASE(exec_sizes_wrap_null_block) {
    base(MACH);
    uint32_t V = (uint32_t)(uintptr_t)(g_dram + 0x80000);
    SH(I_TEXT)->sh_type = SHT_NOBITS;       /* nothing to copy to address 0: the first copy is the one aimed at V */
    memcpy(E + 0x2F8, "PWND", 4);
    add(N_BSS,  SHT_NOBITS,   SHF_ALLOC | SHF_EXECINSTR, 0,     V - 16,         0, 0, 4, 0);
    add(N_DATA, SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR, 0x2F8, 4,              0, 0, 4, 0);
    add(N_BSS,  SHT_NOBITS,   SHF_ALLOC | SHF_EXECINSTR, 0,     0u - 4u - V,    0, 0, 4, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "module whose executable sizes wrap to 0 was loaded");
    return 0;
}

/* sh_addralign 0x7FFFD (not a power of two) moves the next section to
 * +0x80000, and 0xFFF80000 makes the following round-up wrap back to 0. The
 * block stays 4 bytes while the copy lands at +0x80000. */
CASE(align_wraps_offset) {
    base(MACH);
    memcpy(E + 0x2F8, "PWND", 4);
    add(N_DATA, SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, 0x2F8, 4, 0, 0, 0x7FFFDu, 0);
    add(N_DATA, SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, 0x2F8, 4, 0, 0, 0xFFF80000u, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "module with a wrapping sh_addralign was loaded");
    return 0;
}

CASE(align_not_power_of_two) {
    base(MACH);
    add(N_DATA, SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, 0x2F8, 4, 0, 0, 24, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "sh_addralign=24 accepted");
    return 0;
}

/* A power of two, but 64 KB: padding alone would blow the 32 KB data limit. */
CASE(align_over_cap) {
    base(MACH);
    add(N_DATA, SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, 0x2F8, 4, 0, 0, 0x10000u, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "sh_addralign=0x10000 accepted");
    return 0;
}

/* A SYMTAB flagged SHF_ALLOC was skipped when the blocks were sized
 * (the SYMTAB test comes before the ALLOC test) but copied when they were
 * filled (the copy only tests ALLOC): a linear overflow of the data block. */
CASE(symtab_flagged_alloc) {
    base(MACH);
    uint32_t sz = finish();
    SH(I_SYMTAB)->sh_flags = SHF_ALLOC;
    espm_module_t m;
    int rc = do_load(sz, &m);
    EXPECT(rc != 0, "a SYMTAB flagged SHF_ALLOC was loaded");
    return 0;
}

CASE(strtab_flagged_alloc) {
    base(MACH);
    uint32_t sz = finish();
    SH(I_STRTAB)->sh_flags = SHF_ALLOC;
    espm_module_t m;
    int rc = do_load(sz, &m);
    EXPECT(rc != 0, "a STRTAB flagged SHF_ALLOC was loaded");
    return 0;
}

CASE(null_type_flagged_alloc) {
    base(MACH);
    add(0, SHT_NULL, SHF_ALLOC | SHF_WRITE, 0x2F8, 4, 0, 0, 4, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a SHT_NULL section flagged SHF_ALLOC was loaded");
    return 0;
}

/* The fuzzer's favourite: a type nobody defined. */
CASE(unknown_type_flagged_alloc) {
    base(MACH);
    add(N_DATA, 0xBE9FEF04u, SHF_ALLOC | SHF_WRITE, 0x2F8, 4, 0, 0, 4, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a section of unknown type flagged SHF_ALLOC was loaded");
    return 0;
}

/* Boundaries, both ways: exactly at the limit loads, 4 bytes over does not.
 * These pass before the fix too; they guard the new arithmetic against an
 * off-by-one in either direction. */
CASE(limit_boundary_data_ok) {
    base(MACH);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, ESPM_MAX_DATA_SIZE - 4, 0, 0, 4, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "data block exactly at the limit refused, rc=%d", rc);
    return 0;
}
CASE(limit_boundary_data_over) {
    base(MACH);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, ESPM_MAX_DATA_SIZE, 0, 0, 4, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "data block 4 bytes over the limit accepted");
    return 0;
}
CASE(limit_boundary_code_ok) {
    base(MACH);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_EXECINSTR, 0, ESPM_MAX_CODE_SIZE - 16, 0, 0, 4, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "code block exactly at the limit refused, rc=%d", rc);
    return 0;
}
CASE(limit_boundary_code_over) {
    base(MACH);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_EXECINSTR, 0, ESPM_MAX_CODE_SIZE - 12, 0, 0, 4, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "code block 4 bytes over the limit accepted");
    return 0;
}

/* An empty ALLOC section in a class that has no block must not turn
 * NULL into a section base. The module still loads; under UBSan the old code
 * reports "applying zero offset to null pointer". */
CASE(empty_section_without_block) {
    base(MACH);
    SH(I_DATA)->sh_flags = 0;                                   /* no data section is loaded */
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, 0, 0, 0, 4, 0);   /* ...except an empty one */
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "module with an empty data section refused, rc=%d", rc);
    EXPECT(m.data == NULL, "no data block expected");
    return 0;
}
