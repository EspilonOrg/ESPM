/* SPDX-License-Identifier: MIT */
/*
 * Group "reqapi": the optional espm_required_api symbol. The loader
 * read a 32-bit word at base + st_value with st_value taken from the ELF.
 */

/* st_value 0x80000 in a 4-byte section. The page there is unreadable: a read
 * that leaves the section faults (the old code dies on SIGSEGV). */
CASE(reqapi_oob_read) {
    base(MACH);
    sym(S_REQAPI, GLOBAL(STT_OBJECT), I_DATA, 0x80000, 4);
    mprotect(g_dram + 0x80000, 4096, PROT_NONE);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    mprotect(g_dram + 0x80000, 4096, PROT_READ | PROT_WRITE);
    EXPECT(rc != 0, "an espm_required_api outside its section was accepted");
    return 0;
}

/* The word straddles the end of its section: [2,6) in a 4-byte .data. The two
 * bytes past the section read as zero here, so an unchecked read sees API
 * version 0 and accepts the module. */
CASE(reqapi_straddles_section_end) {
    base(MACH);
    sym(S_REQAPI, GLOBAL(STT_OBJECT), I_DATA, 2, 4);
    memset(g_dram + 4, 0, 16);
    own(g_dram, 4, 16);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "an espm_required_api straddling the end of its section was accepted");
    return 0;
}

/* Controls: the declared version is still read, and still enforced. */
CASE(reqapi_in_bounds_ok) {
    base(MACH);                                                   /* .data holds 1 */
    sym(S_REQAPI, GLOBAL(STT_OBJECT), I_DATA, 0, 4);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "a module declaring API 1 was refused, rc=%d", rc);
    return 0;
}
CASE(reqapi_too_new) {
    base(MACH);
    uint32_t v = ESPM_API_VERSION + 1;
    memcpy(E + 0x2F0, &v, 4);
    sym(S_REQAPI, GLOBAL(STT_OBJECT), I_DATA, 0, 4);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a module needing a newer syscall table was accepted");
    return 0;
}

/* A declaration in .bss reads as 0 = "none declared", as before. */
CASE(reqapi_in_nobits_is_zero) {
    base(MACH);
    int bss = add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, 8, 0, 0, 4, 0);
    sym(S_REQAPI, GLOBAL(STT_OBJECT), (uint16_t)bss, 0, 4);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "an espm_required_api in .bss was refused, rc=%d", rc);
    return 0;
}
