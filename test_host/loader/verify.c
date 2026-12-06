/* SPDX-License-Identifier: MIT */
/*
 * Host test for espm_verify.c: the life of the signing key (init, deinit, init again).
 *
 * The REAL espm_verify.c is included, so that its two statics (s_sign_key, s_key_ready) can be
 * read. The mbedTLS calls it makes are replaced by models (the declarations are in
 * stubs/mbedtls/): a mixing function in place of HKDF and HMAC, memcmp, and a zeroize that really
 * erases and counts its calls. Nothing here tests mbedTLS; it tests what ESPM does with the key
 * around those calls: when it holds one, when it is gone, and what is refused in between.
 *
 * It also says what a deinit that lands while a verification runs can change: the model of the HMAC
 * runs a hook at its entry (g_hmac_hook), which stands for another task acting after the readiness
 * test and before the key is read. That proves what ESPM hands to the HMAC, not an interleaving of
 * two real tasks.
 *
 * What this binary does not say: that the real HMAC accepts what the real signer produces. That
 * is the business of the C3PO signing tool and of a board.
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"   /* the stub: it counts the open critical sections (stub_critical_depth) */
#include "espm_verify.c"

/* ---- models of the mbedTLS calls ---------------------------------------------------------------- */

static int         g_zeroize_calls;
static const void *g_zeroize_ptr;
static size_t      g_zeroize_len;
static int         g_hkdf_rc;           /* what the HKDF model answers: 0 = success */

/* A mixing function with the shape of the real ones: every output byte depends on both inputs and
 * on its own position. Not cryptography: two different keys or messages give different outputs. */
static void mix(const unsigned char *a, size_t al, const unsigned char *b, size_t bl,
                unsigned char *out, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        uint32_t h = 2166136261u ^ (uint32_t)(i * 0x9E3779B1u);
        for (size_t k = 0; k < al; k++) { h ^= a[k]; h *= 16777619u; }
        for (size_t k = 0; k < bl; k++) { h ^= b[k]; h *= 16777619u; }
        out[i] = (unsigned char)(h ^ (h >> 8) ^ (h >> 16) ^ (h >> 24));
    }
}

const mbedtls_md_info_t *mbedtls_md_info_from_type(mbedtls_md_type_t t)
{
    static const int sha256;            /* any address will do: the models never read it */
    return t == MBEDTLS_MD_SHA256 ? (const mbedtls_md_info_t *)&sha256 : NULL;
}

int mbedtls_hkdf(const mbedtls_md_info_t *md, const unsigned char *salt, size_t salt_len,
                 const unsigned char *ikm, size_t ikm_len, const unsigned char *info, size_t info_len,
                 unsigned char *okm, size_t okm_len)
{
    (void)md; (void)salt; (void)salt_len;
    if (g_hkdf_rc) return g_hkdf_rc;
    mix(ikm, ikm_len, info, info_len, okm, okm_len);
    return 0;
}

/* The hook runs once, at the entry of the HMAC model, before the model reads the key it was given.
 * g_hmac_depth is the number of critical sections open at that entry (-1: the model was not called). */
static void (*g_hmac_hook)(void);
static int   g_hmac_depth = -1;

int mbedtls_md_hmac(const mbedtls_md_info_t *md, const unsigned char *key, size_t keylen,
                    const unsigned char *in, size_t ilen, unsigned char *out)
{
    (void)md;
    g_hmac_depth = stub_critical_depth;
    if (g_hmac_hook) { void (*h)(void) = g_hmac_hook; g_hmac_hook = NULL; h(); }
    mix(key, keylen, in, ilen, out, 32);
    return 0;
}

int mbedtls_ct_memcmp(const void *a, const void *b, size_t n) { return memcmp(a, b, n); }

void mbedtls_platform_zeroize(void *buf, size_t len)
{
    g_zeroize_calls++; g_zeroize_ptr = buf; g_zeroize_len = len;
    memset(buf, 0, len);
}

/* ---- checks ------------------------------------------------------------------------------------- */

static int g_checks, g_failed;

static void check(const char *name, bool ok)
{
    g_checks++;
    if (ok) printf("  ok   %s\n", name);
    else  { g_failed++; printf("  FAIL %s\n", name); }
}

static bool key_is_zero(void)
{
    for (size_t i = 0; i < sizeof(s_sign_key); i++) if (s_sign_key[i]) return false;
    return true;
}

#define ELF_LEN 100
static uint8_t g_master[32];
static uint8_t g_blob[32 + ELF_LEN];    /* [HMAC][ELF], signed with the key derived from g_master */

static void make_blob(void)
{
    uint8_t key[32];
    mix(g_master, sizeof(g_master), (const unsigned char *)"espm-sign", 9, key, sizeof(key));
    for (size_t i = 0; i < ELF_LEN; i++) g_blob[32 + i] = (uint8_t)(0x7F ^ (i * 7));
    mix(key, sizeof(key), g_blob + 32, ELF_LEN, g_blob, 32);
}

int main(void)
{
    const void *elf = NULL; size_t elf_len = 0; espm_err_t rc;

    for (size_t i = 0; i < sizeof(g_master); i++) g_master[i] = (uint8_t)(0xA0 + i);
    make_blob();

    /* No key yet. */
    rc = espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len);
    check("blob refused before init, ESPM_ERR_INVALID", rc == ESPM_ERR_INVALID);

    /* Arguments that must not start anything and must not change anything. */
    check("init(NULL key) is ESPM_ERR_INVALID", espm_verify_init(NULL, 32) == ESPM_ERR_INVALID);
    check("init(key, 0) is ESPM_ERR_INVALID", espm_verify_init(g_master, 0) == ESPM_ERR_INVALID);
    check("bad arguments leave no key behind", !s_key_ready && key_is_zero());

    /* A normal init. */
    check("init(key) is ESPM_OK", espm_verify_init(g_master, sizeof(g_master)) == ESPM_OK);
    check("after init the signing key is held", s_key_ready && !key_is_zero());
    rc = espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len);
    check("signed blob accepted after init, ELF starts at blob + 32",
          rc == ESPM_OK && elf == g_blob + 32 && elf_len == ELF_LEN);
    uint8_t bad[sizeof(g_blob)];
    memcpy(bad, g_blob, sizeof(bad)); bad[60] ^= 1;
    check("blob with one changed byte refused, ESPM_ERR_SIGNATURE",
          espm_verify_blob(bad, sizeof(bad), &elf, &elf_len) == ESPM_ERR_SIGNATURE);

    /* A verification and an init wipe the copy of the key they make: 32 bytes, and not the shared key. */
    {
        int z = g_zeroize_calls;
        rc = espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len);
        check("a verification wipes the copy of the key it made, 32 bytes, not the shared key",
              rc == ESPM_OK && g_zeroize_calls == z + 1 && g_zeroize_ptr != s_sign_key && g_zeroize_len == 32);
    }

    /* deinit: the key goes, and with it every verification. The count is taken around the deinit alone. */
    int z0 = g_zeroize_calls;
    espm_verify_deinit();
    check("deinit erases the signing key", key_is_zero());
    check("deinit erases it with mbedtls_platform_zeroize(s_sign_key, 32), once",
          g_zeroize_calls == z0 + 1 && g_zeroize_ptr == s_sign_key && g_zeroize_len == 32);
    check("deinit clears the ready flag", !s_key_ready);
    elf = NULL; elf_len = 0;
    rc = espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len);
    check("the blob accepted a moment ago is refused after deinit, ESPM_ERR_INVALID",
          rc == ESPM_ERR_INVALID);
    check("a refused blob publishes nothing", elf == NULL && elf_len == 0);

    espm_verify_deinit();
    check("deinit twice: key still zero, not ready, blob still refused",
          key_is_zero() && !s_key_ready &&
          espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len) == ESPM_ERR_INVALID);

    /* The derivation fails: no key is held afterwards. */
    g_hkdf_rc = -0x0100;
    check("failed derivation is ESPM_ERR_INVALID and holds no key",
          espm_verify_init(g_master, sizeof(g_master)) == ESPM_ERR_INVALID && !s_key_ready);
    g_hkdf_rc = 0;

    /* A new init brings verification back. */
    check("init after deinit is ESPM_OK", espm_verify_init(g_master, sizeof(g_master)) == ESPM_OK);
    rc = espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len);
    check("the same blob is accepted again after a new init",
          rc == ESPM_OK && elf == g_blob + 32 && elf_len == ELF_LEN);

    /* A derivation that fails changes nothing: the key already held keeps verifying. */
    g_hkdf_rc = -0x0100;
    check("a failed derivation after a good init is ESPM_ERR_INVALID",
          espm_verify_init(g_master, sizeof(g_master)) == ESPM_ERR_INVALID);
    g_hkdf_rc = 0;
    check("  the key already held still verifies",
          s_key_ready && espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len) == ESPM_OK);

    /* A deinit that lands during a verification (the hook runs at the entry of the HMAC model). The key the verification
     * began with is the one it ends with; the shared key, erased meanwhile, is not read, and no blob is judged under a key
     * of zeros. */
    {
        uint8_t zero_key[32] = {0};
        uint8_t zero_signed[sizeof(g_blob)];
        memcpy(zero_signed + 32, g_blob + 32, ELF_LEN);
        mix(zero_key, sizeof(zero_key), zero_signed + 32, ELF_LEN, zero_signed, 32);   /* signed with the all-zero key */

        elf = NULL; elf_len = 0;
        g_hmac_hook = espm_verify_deinit;
        rc = espm_verify_blob(zero_signed, sizeof(zero_signed), &elf, &elf_len);
        check("deinit during a verification: a blob signed with the all-zero key is refused, ESPM_ERR_SIGNATURE",
              rc == ESPM_ERR_SIGNATURE);
        check("  it publishes nothing", elf == NULL && elf_len == 0);
        check("  the deinit did run: no key, not ready", g_hmac_hook == NULL && key_is_zero() && !s_key_ready);
        check("  the HMAC ran outside any critical section", g_hmac_depth == 0);

        check("init after that deinit is ESPM_OK", espm_verify_init(g_master, sizeof(g_master)) == ESPM_OK);
        elf = NULL; elf_len = 0;
        g_hmac_hook = espm_verify_deinit;
        rc = espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len);
        check("deinit during a verification: the blob signed with the key it began with is accepted",
              rc == ESPM_OK && elf == g_blob + 32 && elf_len == ELF_LEN);
        check("  and the next one is refused, ESPM_ERR_INVALID",
              espm_verify_blob(g_blob, sizeof(g_blob), &elf, &elf_len) == ESPM_ERR_INVALID);
    }

    printf("# verify: %d check(s), %d failed\n", g_checks, g_failed);
    return g_failed != 0;
}
