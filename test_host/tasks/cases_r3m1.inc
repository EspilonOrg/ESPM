/* SPDX-License-Identifier: MIT */
/*
 * Group "r3m1": a core id the chip does not have. mod_load <name> <core>
 * (and the persistent autoload) hands core_id to espm_registry_load unchecked; it
 * reaches xTaskCreatePinnedToCore, whose configASSERT aborts: the board reboots on
 * a typing mistake. The model counts that assert in sim_assert_fail.
 *
 * Valid: ESPM_CORE_ANY (-1) and 0 .. portNUM_PROCESSORS-1. Everything else is
 * refused with ESPM_ERR_INVALID before a registry slot is touched.
 */

CASE(r3m1_core_id_bound) {
    static const struct { int cores, core; bool ok; } row[] = {
        { 1, -1, true  }, { 1, 0, true  }, { 1, 1, false }, { 1, 2, false },
        { 1, -2, false }, { 1, 99, false },
        { 2, -1, true  }, { 2, 0, true  }, { 2, 1, true  }, { 2, 2, false },
        { 2, -2, false }, { 2, 99, false },
    };
    for (size_t i = 0; i < sizeof(row) / sizeof(row[0]); i++) {
        sim_reset();
        sim_cores = row[i].cores;
        EXPECT(espm_registry_init() == ESPM_OK, "registry init");
        espm_err_t rc = load_cfg("M", 0, row[i].core);
        espm_registry_entry_t e;
        bool listed = entry_info("M", &e);
        if (row[i].ok) {
            EXPECT(rc == ESPM_OK, "cores=%d core_id=%d must load, rc=%d",
                   row[i].cores, row[i].core, rc);
        } else {
            EXPECT(rc == ESPM_ERR_INVALID, "cores=%d core_id=%d: rc=%d, expected ESPM_ERR_INVALID",
                   row[i].cores, row[i].core, rc);
            EXPECT(sim_assert_fail == 0,
                   "cores=%d core_id=%d reached xTaskCreatePinnedToCore (the assert reboots the board)",
                   row[i].cores, row[i].core);
            EXPECT(!listed, "cores=%d core_id=%d left a registry entry behind",
                   row[i].cores, row[i].core);
        }
    }
    END;
}
