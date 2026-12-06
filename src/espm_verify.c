/* SPDX-License-Identifier: MIT */
/*
 * ESPM - HMAC-SHA256 Signature Verification
 */
#include "espm_verify.h"
#include "espm_types.h"

#include <string.h>
#include <mbedtls/hkdf.h>
#include <mbedtls/md.h>
#include <mbedtls/constant_time.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"

static const char *TAG = "espm_vfy";

/* The key and its flag are written by espm_verify_init() and espm_verify_deinit(), on whatever task calls them, and
 * read by espm_verify_blob(). Every access to the two statics below is made inside a critical section on s_key_lock,
 * and it is short: a copy of 32 bytes. espm_verify_blob() works on the copy it took there, and the HMAC of a whole ELF
 * runs outside the critical section, under the key the verification began with. A deinit that lands meanwhile cannot
 * change what that verification computes with. */
static portMUX_TYPE s_key_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t s_sign_key[32];
static bool    s_key_ready = false;

espm_err_t espm_verify_init(const uint8_t *master_key, size_t key_len)
{
    if (!master_key || key_len == 0) {
        return ESPM_ERR_INVALID;
    }

    const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (!md) {
        ESP_LOGE(TAG, "SHA-256 md info unavailable");
        return ESPM_ERR_INVALID;
    }

    /* Derived into a copy and published in one step: a verification never reads a half-written key, and a derivation
     * that fails leaves the key already held (if any) as it was. */
    uint8_t key[sizeof(s_sign_key)];
    static const uint8_t info[] = "espm-sign";
    int ret = mbedtls_hkdf(md,
                           NULL, 0,                  /* salt (none) */
                           master_key, key_len,      /* input key material */
                           info, sizeof(info) - 1,   /* info string */
                           key, sizeof(key));
    if (ret != 0) {
        mbedtls_platform_zeroize(key, sizeof(key));
        ESP_LOGE(TAG, "HKDF failed: -0x%04x", (unsigned)-ret);
        return ESPM_ERR_INVALID;
    }

    portENTER_CRITICAL(&s_key_lock);
    memcpy(s_sign_key, key, sizeof(s_sign_key));
    s_key_ready = true;
    portEXIT_CRITICAL(&s_key_lock);
    mbedtls_platform_zeroize(key, sizeof(key));

    ESP_LOGI(TAG, "signing key derived");
    return ESPM_OK;
}

void espm_verify_deinit(void)
{
    portENTER_CRITICAL(&s_key_lock);
    mbedtls_platform_zeroize(s_sign_key, sizeof(s_sign_key));
    s_key_ready = false;
    portEXIT_CRITICAL(&s_key_lock);
}

/* The verification proper, under a key the caller holds a copy of. */
static espm_err_t verify_with_key(const uint8_t *key, const void *blob, size_t blob_size,
                                  const void **elf_out, size_t *elf_size_out)
{
    if (!blob || !elf_out || !elf_size_out) {
        return ESPM_ERR_INVALID;
    }
    if (blob_size <= ESPM_HMAC_LEN) {
        ESP_LOGE(TAG, "blob too small");
        return ESPM_ERR_SIGNATURE;
    }

    const uint8_t *blob_bytes  = (const uint8_t *)blob;
    const uint8_t *expected    = blob_bytes;                    /* first 32 bytes */
    const uint8_t *elf_data    = blob_bytes + ESPM_HMAC_LEN;
    size_t         elf_len     = blob_size  - ESPM_HMAC_LEN;

    /* Compute HMAC-SHA256 over the ELF portion */
    uint8_t computed[32];
    const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    int ret = mbedtls_md_hmac(md,
                              key, sizeof(s_sign_key),
                              elf_data, elf_len,
                              computed);
    if (ret != 0) {
        ESP_LOGE(TAG, "HMAC computation failed: -0x%04x", (unsigned)-ret);
        return ESPM_ERR_SIGNATURE;
    }

    /* Constant-time comparison via mbedTLS helper */
    if (mbedtls_ct_memcmp(computed, expected, 32) != 0) {
        ESP_LOGE(TAG, "signature mismatch");
        return ESPM_ERR_SIGNATURE;
    }

    *elf_out      = elf_data;
    *elf_size_out = elf_len;
    ESP_LOGI(TAG, "blob verified, ELF size=%u", (unsigned)elf_len);
    return ESPM_OK;
}

espm_err_t espm_verify_blob(const void *blob, size_t blob_size,
                            const void **elf_out, size_t *elf_size_out)
{
    uint8_t key[sizeof(s_sign_key)];
    bool    ready;

    portENTER_CRITICAL(&s_key_lock);
    ready = s_key_ready;
    if (ready) {
        memcpy(key, s_sign_key, sizeof(key));
    }
    portEXIT_CRITICAL(&s_key_lock);
    if (!ready) {
        ESP_LOGE(TAG, "key not initialised");
        return ESPM_ERR_INVALID;
    }

    espm_err_t err = verify_with_key(key, blob, blob_size, elf_out, elf_size_out);
    mbedtls_platform_zeroize(key, sizeof(key));
    return err;
}
