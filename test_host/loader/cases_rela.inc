/* SPDX-License-Identifier: MIT */
/*
 * Group "rela": relocation sections the loader does not implement or cannot
 * read. The entry-size and size-multiple halves are in group "elf",
 * where validate refuses them.
 */

/* SHT_REL is never processed: the module loaded with its relocations undone. */
CASE(rel_section_refused) {
    base(MACH);
    benign_rela(0x280);
    add(N_RELA, SHT_REL, 0, 0x280, 8, I_SYMTAB, I_DATA, 4, 8);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a SHT_REL section aimed at .data was accepted");
    return 0;
}

/* Controls: relocation sections for sections that are not loaded are skipped
 * (that is what .rela.debug_* looks like), and a bad offset is still refused. */
CASE(rela_to_unloaded_section_skipped) {
    base(MACH);
    benign_rela(0x280);
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_STRTAB, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "a RELA aimed at a non-loaded section was refused, rc=%d", rc);
    return 0;
}
CASE(rela_offset_past_section) {
    base(MACH);
    benign_rela(0x280);
    RELA(0)->r_offset = 0x10;                        /* .data is 4 bytes */
    add(N_RELA, SHT_RELA, 0, 0x280, 12, I_SYMTAB, I_DATA, 4, 12);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a relocation past the end of its section was applied");
    return 0;
}
