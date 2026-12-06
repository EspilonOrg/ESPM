/* SPDX-License-Identifier: MIT */
/*
 * Group "elf": the shape of the ELF itself. The section name table,
 * the tables read as arrays of structs (they must be aligned and have the exact
 * entry size), and the entry size of the section headers.
 *
 * On x86 a misaligned load does not fault, so the misalignment cases check
 * that the module is REFUSED, which is what keeps a 32-bit load from faulting
 * on the Xtensa and RISC-V cores the structure is read on.
 */

/* a section name table declared NOBITS at offset 0xFFFFFF00. validate
 * skips the bounds of NOBITS, elf_ptr()'s offset+len wraps, and the section
 * names are read from before the image. */
CASE(shstrtab_nobits_wrap) {
    base(MACH);
    SH(I_SHSTR)->sh_type = SHT_NOBITS; SH(I_SHSTR)->sh_offset = 0xFFFFFF00u; SH(I_SHSTR)->sh_size = 0x200;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a NOBITS section name table was accepted");
    return 0;
}

CASE(shstrtab_unterminated) {
    base(MACH);
    E[0x3C0 + sizeof(SHSTR) - 1] = 'x';
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a section name table without a final NUL was accepted");
    return 0;
}

CASE(shstrndx_out_of_range) {
    base(MACH);
    ((Elf32_Ehdr *)E)->e_shstrndx = 99;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "e_shstrndx past the section table was accepted");
    return 0;
}

CASE(shstrndx_zero) {
    base(MACH);
    ((Elf32_Ehdr *)E)->e_shstrndx = 0;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "an ELF with no section name table was accepted");
    return 0;
}

/* tables read as arrays of structs must be aligned */
CASE(shoff_misaligned) {
    base(MACH);
    uint32_t sz = finish();
    memmove(E + SHOFF + 1, E + SHOFF, nsh * sizeof(Elf32_Shdr));
    ((Elf32_Ehdr *)E)->e_shoff = SHOFF + 1;
    espm_module_t m;
    int rc = do_load(sz, &m);
    EXPECT(rc != 0, "an odd e_shoff was accepted");
    return 0;
}

CASE(shentsize_not_40) {
    base(MACH);
    uint32_t sz = finish();
    uint8_t tmp[16 * 44];
    memset(tmp, 0, sizeof(tmp));
    for (int i = 0; i < nsh; i++) memcpy(tmp + i * 44, SH(i), sizeof(Elf32_Shdr));
    memcpy(E + SHOFF, tmp, nsh * 44);
    ((Elf32_Ehdr *)E)->e_shentsize = 44;
    espm_module_t m;
    int rc = do_load(sz, &m);
    EXPECT(rc != 0, "e_shentsize=44 accepted");
    return 0;
}

CASE(symtab_misaligned) {
    base(MACH);
    uint32_t sz = finish();
    memmove(E + 0x201, E + 0x200, nsym * 16);
    SH(I_SYMTAB)->sh_offset = 0x201;
    espm_module_t m;
    int rc = do_load(sz, &m);
    EXPECT(rc != 0, "a symbol table at an odd offset was accepted");
    return 0;
}

CASE(symtab_entsize_wrong) {
    base(MACH);
    uint32_t sz = finish();
    SH(I_SYMTAB)->sh_entsize = 24;
    espm_module_t m;
    int rc = do_load(sz, &m);
    EXPECT(rc != 0, "a symbol table with sh_entsize=24 was accepted");
    return 0;
}

CASE(rela_misaligned) {
    base(MACH);
    benign_rela(0x281);
    add(N_RELA, SHT_RELA, 0, 0x281, 12, I_SYMTAB, I_DATA, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a RELA section at an odd offset was accepted");
    return 0;
}

/* sh_entsize of a RELA was never looked at. */
CASE(rela_entsize_wrong) {
    base(MACH);
    benign_rela(0x280);
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_DATA, 4, 24);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a RELA section with sh_entsize=24 was accepted");
    return 0;
}

CASE(rela_size_not_multiple) {
    base(MACH);
    benign_rela(0x280);
    add(N_RELA, SHT_RELA, 0, 0x280, 13, I_SYMTAB, I_DATA, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a RELA section of 13 bytes was accepted");
    return 0;
}

/* Control for the three RELA cases above: the same relocation, well formed. */
CASE(rela_well_formed) {
    base(MACH);
    benign_rela(0x280);
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_DATA, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "a well formed RELA section was refused, rc=%d", rc);
    return 0;
}
