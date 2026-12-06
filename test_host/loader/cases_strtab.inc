/* SPDX-License-Identifier: MIT */
/*
 * Group "strtab": the TYPE of the two string tables. A mutation run (removing
 * the sh_type != SHT_STRTAB test of check_strtab()) found no case that saw it fall:
 * shstrtab_nobits_wrap is also refused by the bounds that come first in the same
 * function. Here every bound is fine - the table is inside the image, non-empty,
 * NUL-terminated - and only the type is wrong, so only that test can refuse it.
 */

/* The section name table typed PROGBITS (it is not flagged SHF_ALLOC: nothing loads it). */
CASE(shstrtab_wrong_type) {
    base(MACH);
    SH(I_SHSTR)->sh_type = SHT_PROGBITS;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a section name table of type PROGBITS was accepted");
    return 0;
}

/* Same for the symbol string table. */
CASE(strtab_wrong_type) {
    base(MACH);
    SH(I_STRTAB)->sh_type = SHT_PROGBITS;
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a symbol string table of type PROGBITS was accepted");
    return 0;
}
