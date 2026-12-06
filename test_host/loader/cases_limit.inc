/* SPDX-License-Identifier: MIT */
/*
 * Group "limit": the alignment PAD against a size limit that is not a multiple of
 * the alignment. run.sh builds this group alone, with
 *     CONFIG_ESPM_MAX_DATA_SIZE = CONFIG_ESPM_MAX_CODE_SIZE = 10000.
 * Kconfig allows it (data 1024..65536, code 4096..131072). The default limits
 * (32768, 65536) are multiples of 4096, and then a pad can never cross the limit,
 * which is why a mutation run (removing `pad > limit - c` in
 * espm_layout_place) found no case that saw it fall.
 *
 * With 10000 and sections aligned on 4096, the cursor lands at 9096 after two
 * sections and the next pad (3192) takes it to 12288, past the limit. Without the
 * guard, `limit - c` then wraps in the size test that follows and the LAST section
 * passes: a data block larger than the limit is allocated.
 */

/* The build really has the odd limit: a test that silently ran with 32768 would prove nothing. */
CASE(limit_is_not_page_multiple) {
    EXPECT((ESPM_MAX_DATA_SIZE & 4095u) != 0, "ESPM_MAX_DATA_SIZE=%u is a multiple of 4096",
           (unsigned)ESPM_MAX_DATA_SIZE);
    return 0;
}

/* .data (4 B) + 5000 B @4096 -> cursor 9096; + 8 B @4096 -> pad 3192 > 10000 - 9096. */
CASE(pad_straddles_limit) {
    base(MACH);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, 5000, 0, 0, 4096, 0);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, 8,    0, 0, 4096, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "a pad that carries the cursor past the limit was accepted (data block > limit)");
    return 0;
}

/* Witnesses, pass with and without the guard: padding that fits is not refused, and the
 * limit is exact once the pad is counted. .data 4 B + 1000 B @4096 -> 5096; pad to 8192. */
CASE(pad_then_exact_fit_ok) {
    base(MACH);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, 1000, 0, 0, 4096, 0);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, ESPM_MAX_DATA_SIZE - 8192, 0, 0, 4096, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc == 0, "data block exactly at the limit after a pad refused, rc=%d", rc);
    return 0;
}
CASE(pad_then_one_over) {
    base(MACH);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, 1000, 0, 0, 4096, 0);
    add(N_BSS, SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0, ESPM_MAX_DATA_SIZE - 8192 + 1, 0, 0, 4096, 0);
    espm_module_t m;
    int rc = do_load(finish(), &m);
    EXPECT(rc != 0, "data block one byte over the limit after a pad accepted");
    return 0;
}
