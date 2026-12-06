/* SPDX-License-Identifier: MIT */
/*
 * Group "zero": executable memory that is not copied from the file must not
 * keep what the heap held before. The arenas start filled with the
 * canary byte, which stands for "previous contents".
 */
CASE(exec_nobits_zeroed) {
    base(MACH);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_EXECINSTR, 0, 16, 0, 0, 4, 0);   /* .text is 16 bytes, this follows it */
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "module refused, rc=%d", rc);
    const uint8_t *t = (const uint8_t *)m.text;
    EXPECT(t != NULL, "no executable block");
    for (int i = 16; i < 32; i++)
        EXPECT(t[i] == 0, "executable NOBITS byte %d holds stale heap (0x%02x)", i, t[i]);
    return 0;
}
