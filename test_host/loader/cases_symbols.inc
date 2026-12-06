/* SPDX-License-Identifier: MIT */
/*
 * Group "symbols": where symbols point. The module_entry symbol, the special
 * section indices and the same bound applied to every defined symbol.
 */

/* module_entry must point inside the executable code */
CASE(entry_far_outside) {
    base(MACH);
    SYM(1)->st_value = 0x7FFFFFF0u;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "module_entry at .text+0x7FFFFFF0 accepted");
    return 0;
}
CASE(entry_one_past_end) {
    base(MACH);
    SYM(1)->st_value = 16;                           /* .text is 16 bytes: no instruction there */
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "module_entry one byte past its section accepted");
    return 0;
}
CASE(entry_in_data_section) {
    base(MACH);
    SYM(1)->st_shndx = I_DATA;
    SYM(1)->st_value = 0;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "module_entry inside a non-executable section accepted");
    return 0;
}
CASE(entry_inside_ok) {
    base(MACH);
    SYM(1)->st_value = 12;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "module_entry inside .text refused, rc=%d", rc);
    return 0;
}

/* SHN_COMMON resolved to address 0 and a relocation against it applied. */
CASE(common_symbol) {
    base(MACH);
    sym(S_FOO, GLOBAL(STT_OBJECT), 0xFFF2, 4, 4);
    RELA(0)->r_offset = 0; RELA(0)->r_info = (2u << 8) | R32; RELA(0)->r_addend = 0;
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_DATA, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a SHN_COMMON symbol was accepted");
    return 0;
}

/* Even a LOCAL symbol must name a section that exists. */
CASE(shndx_past_table) {
    base(MACH);
    sym(S_FOO, LOCALSYM(STT_OBJECT), 20, 0, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a symbol in section 20 of a 6-section ELF was accepted");
    return 0;
}

/* Any defined symbol stays inside its section (one past the end is the usual
 * end-of-section label and stays legal). */
CASE(symbol_value_past_section) {
    base(MACH);
    sym(S_FOO, GLOBAL(STT_OBJECT), I_DATA, 0x1000, 4);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a symbol 0x1000 bytes into a 4-byte section was accepted");
    return 0;
}
CASE(symbol_value_at_section_end_ok) {
    base(MACH);
    sym(S_FOO, GLOBAL(STT_OBJECT), I_DATA, 4, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "an end-of-section symbol was refused, rc=%d", rc);
    return 0;
}
