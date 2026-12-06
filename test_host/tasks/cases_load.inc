/* SPDX-License-Identifier: MIT */
/*
 * Group "load": what espm_registry_load() reports when the verifier refuses a blob.
 *
 * espm_verify_blob() has codes of its own: ESPM_ERR_INVALID when it holds no key (before
 * espm_verify_init(), or after espm_verify_deinit()), ESPM_ERR_SIGNATURE for a blob that is short
 * or whose HMAC does not match. The registry does not forward them: every refusal by the verifier
 * makes the load return ESPM_ERR_SIGNATURE, and the slot reserved for the module is given back.
 * That is what an integrator sees from the loader once it has erased the signing key, and
 * include/espm_verify.h says so. The verifier itself is test_host/loader/verify.c; here it is the
 * stand-in of main.c, and g_verify_rc is what it answers.
 */

CASE(load_verifier_refusal_is_reported_as_signature) {
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    espm_load_config_t c = ESPM_LOAD_CONFIG_DEFAULT();
    c.name = "V"; c.data = g_blob; c.data_size = sizeof(g_blob);
    c.verify = true; c.timeout_ms = 0; c.core_id = ESPM_CORE_ANY;
    espm_registry_entry_t e;

    g_verify_rc = ESPM_ERR_INVALID;             /* the verifier after espm_verify_deinit() */
    espm_err_t rc = espm_registry_load(&c);
    EXPECT(rc == ESPM_ERR_SIGNATURE,
           "a verifier that holds no key made the load return %d, not ESPM_ERR_SIGNATURE", (int)rc);
    EXPECT(!entry_info("V", &e), "the refused module still holds a registry slot");

    g_verify_rc = ESPM_ERR_SIGNATURE;           /* a blob whose HMAC does not match */
    rc = espm_registry_load(&c);
    EXPECT(rc == ESPM_ERR_SIGNATURE, "a bad HMAC made the load return %d", (int)rc);
    EXPECT(!entry_info("V", &e), "the refused module still holds a registry slot");

    g_verify_rc = ESPM_OK;                      /* control: the same load goes through when it accepts */
    sim_run_main_tasks = true;
    rc = espm_registry_load(&c);
    EXPECT(rc == ESPM_OK, "the control load returned %d", (int)rc);
    EXPECT(entry_info("V", &e), "the control module is not in the registry");
    END;
}

/*
 * A module name is a registry key, an NVS namespace and (persisted) an NVS key. A name that does not fit the 15 characters the
 * registry stores is refused instead of being stored cut short and looked up in full, and a name that is another subsystem's
 * namespace or a key shape of the persisted-module store is refused before a slot is touched.
 */
CASE(load_refuses_unusable_names) {
    EXPECT(espm_registry_init() == ESPM_OK, "registry init");
    espm_load_config_t c = ESPM_LOAD_CONFIG_DEFAULT();
    c.data = g_blob; c.data_size = sizeof(g_blob);
    c.verify = true; c.timeout_ms = 0; c.core_id = ESPM_CORE_ANY;
    espm_registry_entry_t e;
    g_verify_rc = ESPM_OK;
    sim_run_main_tasks = true;

    static const char *const bad[] = { "abcdefghijklmnopq", "abcdefghijklmnop", "espm", "espm_idx", "espilon-cfg",
                                       "phy", "nvs.net80211", "foo_c", "foo_t" };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        c.name = bad[i];
        espm_err_t rc = espm_registry_load(&c);
        EXPECT(rc == ESPM_ERR_INVALID, "name '%s' made the load return %d, not ESPM_ERR_INVALID", bad[i], (int)rc);
    }
    int n = espm_registry_list(&e, 1);
    EXPECT(n == 0, "a refused name left %d slot(s) in the registry", n);

    static const char *const good[] = { "abcdefghijklmno", "mod_recon", "usbhid", "a" };
    for (size_t i = 0; i < sizeof(good) / sizeof(good[0]); i++) {
        c.name = good[i];
        espm_err_t rc = espm_registry_load(&c);
        EXPECT(rc == ESPM_OK, "name '%s' made the load return %d", good[i], (int)rc);
        EXPECT(entry_info(good[i], &e), "'%s' is not in the registry after a successful load", good[i]);
    }
    END;
}
