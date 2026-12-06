/* SPDX-License-Identifier: MIT */
/*
 * espilonRTOS - Certificate Store
 *
 * Public certs  → plaintext on SPIFFS (/spiffs/certs/<name>)
 * Private keys  → AES-256-CBC encrypted, then authenticated (/spiffs/certs/<name>.k)
 *                 format: [HMAC-SHA256:32][IV:16][PKCS7-padded ciphertext]
 *
 * Two keys are derived with HKDF-SHA256 from the master key, info
 * "espm-certs-enc" (AES) and "espm-certs-mac" (HMAC).
 * The master key is never stored; only the derived keys live in RAM.
 * A name that ends in ".k" is refused: it would be the key file of another name.
 * SPIFFS bounds a file name by CONFIG_SPIFFS_OBJ_NAME_LEN (path included); a
 * name that fits name_is_safe() but not SPIFFS fails with ESPM_ERR_STORE.
 */
#include "espm_certs.h"
#include "espm_store.h"
#include "esp_log.h"
#include "esp_random.h"

#include <mbedtls/hkdf.h>
#include <mbedtls/md.h>
#include <mbedtls/aes.h>
#include <mbedtls/platform_util.h>
#include <mbedtls/platform.h>

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

static const char *TAG = "espm_certs";

#define CERTS_DIR   ESPM_STORE_BASE "/certs"
#define IV_LEN      16
#define HMAC_LEN    32
#define MAX_CERT    4096   /* max cert or key size in bytes */

/* On-disk format for encrypted private keys:
 *   [HMAC-SHA256: 32B][IV: 16B][AES-256-CBC ciphertext]
 * HMAC covers [IV || ciphertext] and uses a separate derived key, and is
 * verified before any decryption (no padding oracle, no tampered ciphertext).
 */
static uint8_t s_wrap_key[32];   /* AES-256 encryption key */
static uint8_t s_mac_key[32];    /* HMAC-SHA256 authentication key */
static bool    s_key_ready = false;

/* ── Path helpers ────────────────────────────────────────── */

/* Validate cert/key name: no path traversal, reasonable length */
static bool name_is_safe(const char *name)
{
    if (!name || name[0] == '\0') return false;
    size_t len = strlen(name);
    if (len > 48) return false;   /* fits in 72-byte path buffer */
    /* "<x>.k" is the key file of "<x>": no cert may take that name. */
    if (len >= 2 && name[len - 2] == '.' && name[len - 1] == 'k') return false;
    /* No slashes or dots-as-traversal */
    for (size_t i = 0; i < len; i++) {
        if (name[i] == '/' || name[i] == '\\') return false;
        if (name[i] == '.' && (i + 1 < len) && name[i + 1] == '.') return false;
    }
    return true;
}

static void cert_path(char *out, size_t n, const char *name)
{
    snprintf(out, n, "%s/%s", CERTS_DIR, name);
}

static void key_path(char *out, size_t n, const char *name)
{
    snprintf(out, n, "%s/%s.k", CERTS_DIR, name);
}

/* ── Init ────────────────────────────────────────────────── */

espm_err_t espm_certs_init(const uint8_t *master_key, size_t key_len)
{
    if (!master_key || key_len == 0) return ESPM_ERR_INVALID;

    /* A failed re-init must not leave the previous keys marked usable. */
    s_key_ready = false;

    const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (!md) return ESPM_ERR_INVALID;

    static const uint8_t info_enc[] = "espm-certs-enc";
    int ret = mbedtls_hkdf(md,
                           NULL, 0,
                           master_key, key_len,
                           info_enc, sizeof(info_enc) - 1,
                           s_wrap_key, sizeof(s_wrap_key));
    if (ret != 0) {
        ESP_LOGE(TAG, "HKDF enc failed: -0x%04x", (unsigned)-ret);
        mbedtls_platform_zeroize(s_wrap_key, sizeof(s_wrap_key));
        return ESPM_ERR_INVALID;
    }

    static const uint8_t info_mac[] = "espm-certs-mac";
    ret = mbedtls_hkdf(md,
                       NULL, 0,
                       master_key, key_len,
                       info_mac, sizeof(info_mac) - 1,
                       s_mac_key, sizeof(s_mac_key));
    if (ret != 0) {
        ESP_LOGE(TAG, "HKDF mac failed: -0x%04x", (unsigned)-ret);
        mbedtls_platform_zeroize(s_wrap_key, sizeof(s_wrap_key));
        mbedtls_platform_zeroize(s_mac_key, sizeof(s_mac_key));
        return ESPM_ERR_INVALID;
    }

    s_key_ready = true;
    ESP_LOGI(TAG, "cert wrapping key derived");
    return ESPM_OK;
}

void espm_certs_deinit(void)
{
    s_key_ready = false;
    mbedtls_platform_zeroize(s_wrap_key, sizeof(s_wrap_key));
    mbedtls_platform_zeroize(s_mac_key, sizeof(s_mac_key));
}

/* ── Internal: zero-overwrite then remove ───────────────────
 * On SPIFFS a rewrite can land on new pages, so the overwrite is not a
 * guarantee that the old bytes leave the flash; espm_store_wipe() (format)
 * is the erase that is. */

static void secure_delete(const char *path)
{
    FILE *f = fopen(path, "rb+");
    if (f) {
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        rewind(f);
        uint8_t z[32];
        memset(z, 0, sizeof(z));
        while (sz > 0) {
            int c = (sz > (long)sizeof(z)) ? (int)sizeof(z) : (int)sz;
            fwrite(z, 1, c, f);
            sz -= c;
        }
        fclose(f);
    }
    remove(path);
}

/* ── Public certificates (plaintext) ─────────────────────── */

espm_err_t espm_certs_write(const char *name, const void *data, size_t len)
{
    if (!name || !data || len == 0 || !espm_store_is_mounted())
        return ESPM_ERR_INVALID;
    if (!name_is_safe(name)) return ESPM_ERR_INVALID;
    if (len > MAX_CERT) return ESPM_ERR_INVALID;

    char path[72];
    cert_path(path, sizeof(path), name);

    FILE *f = fopen(path, "wb");
    if (!f) {
        ESP_LOGE(TAG, "open '%s' failed", path);
        return ESPM_ERR_STORE;
    }

    size_t written = fwrite(data, 1, len, f);
    fclose(f);
    return (written == len) ? ESPM_OK : ESPM_ERR_STORE;
}

espm_err_t espm_certs_read(const char *name, void *buf, size_t *len)
{
    if (!name || !buf || !len || !espm_store_is_mounted())
        return ESPM_ERR_INVALID;
    if (!name_is_safe(name)) return ESPM_ERR_INVALID;

    char path[72];
    cert_path(path, sizeof(path), name);

    FILE *f = fopen(path, "rb");
    if (!f) return ESPM_ERR_NOT_FOUND;

    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    if (sz < 0) { fclose(f); return ESPM_ERR_STORE; }
    size_t fsize = (size_t)sz;
    rewind(f);

    if (fsize > *len) {
        fclose(f);
        *len = fsize;
        return ESPM_ERR_INVALID;   /* caller: retry with larger buffer */
    }

    size_t n = fread(buf, 1, fsize, f);
    fclose(f);
    *len = n;
    return (n == fsize) ? ESPM_OK : ESPM_ERR_STORE;
}

bool espm_certs_exists(const char *name)
{
    if (!name || !espm_store_is_mounted()) return false;
    if (!name_is_safe(name)) return false;
    char path[72];
    cert_path(path, sizeof(path), name);
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    fclose(f);
    return true;
}

espm_err_t espm_certs_delete(const char *name)
{
    if (!name || !espm_store_is_mounted()) return ESPM_ERR_INVALID;
    if (!name_is_safe(name)) return ESPM_ERR_INVALID;
    char path[72];
    cert_path(path, sizeof(path), name);

    FILE *f = fopen(path, "rb");
    if (!f) return ESPM_ERR_NOT_FOUND;
    fclose(f);

    secure_delete(path);
    return ESPM_OK;
}

/* ── Private keys (AES-256-CBC encrypted) ────────────────── */

espm_err_t espm_certs_write_key(const char *name, const void *data, size_t len)
{
    if (!name || !data || len == 0 || len > MAX_CERT)
        return ESPM_ERR_INVALID;
    if (!name_is_safe(name)) return ESPM_ERR_INVALID;
    if (!s_key_ready || !espm_store_is_mounted())
        return ESPM_ERR_INVALID;

    /*
     * PKCS7 padding: pad length is 16 - (len % 16), range [1..16].
     * When len is already a multiple of 16, a full 16-byte block is added.
     * This ensures the last byte of plaintext is always a pad byte.
     */
    size_t pad     = 16 - (len % 16);
    size_t padded  = len + pad;
    /* on-disk: [HMAC:32][IV:16][ciphertext] */
    size_t out_len = HMAC_LEN + IV_LEN + padded;

    uint8_t *out_buf = malloc(out_len);
    if (!out_buf) return ESPM_ERR_ALLOC;

    uint8_t *plain = malloc(padded);
    if (!plain) { free(out_buf); return ESPM_ERR_ALLOC; }

    /* Random IV at out_buf[HMAC_LEN..HMAC_LEN+IV_LEN) */
    uint8_t *iv_ptr = out_buf + HMAC_LEN;
    for (size_t i = 0; i < IV_LEN; i += 4) {
        uint32_t r = esp_random();
        memcpy(iv_ptr + i, &r, 4);
    }

    /* Build padded plaintext */
    memcpy(plain, data, len);
    memset(plain + len, (uint8_t)pad, pad);

    /* AES-256-CBC encrypt into out_buf[HMAC_LEN+IV_LEN..] */
    uint8_t iv_copy[IV_LEN];
    memcpy(iv_copy, iv_ptr, IV_LEN);

    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    mbedtls_aes_setkey_enc(&aes, s_wrap_key, 256);
    int ret = mbedtls_aes_crypt_cbc(&aes, MBEDTLS_AES_ENCRYPT,
                                     padded, iv_copy, plain,
                                     out_buf + HMAC_LEN + IV_LEN);
    mbedtls_aes_free(&aes);

    mbedtls_platform_zeroize(plain, padded);
    free(plain);

    if (ret != 0) {
        mbedtls_platform_zeroize(out_buf, out_len);
        free(out_buf);
        ESP_LOGE(TAG, "AES encrypt failed: -0x%04x", (unsigned)-ret);
        return ESPM_ERR_STORE;
    }

    /* HMAC-SHA256 over [IV || ciphertext] - written into out_buf[0..32) */
    const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    ret = mbedtls_md_hmac(md,
                          s_mac_key, sizeof(s_mac_key),
                          out_buf + HMAC_LEN, IV_LEN + padded,
                          out_buf);
    if (ret != 0) {
        mbedtls_platform_zeroize(out_buf, out_len);
        free(out_buf);
        ESP_LOGE(TAG, "HMAC failed: -0x%04x", (unsigned)-ret);
        return ESPM_ERR_STORE;
    }

    char path[72];
    key_path(path, sizeof(path), name);
    FILE *f = fopen(path, "wb");
    if (!f) {
        mbedtls_platform_zeroize(out_buf, out_len);
        free(out_buf);
        return ESPM_ERR_STORE;
    }

    size_t written = fwrite(out_buf, 1, out_len, f);
    fclose(f);

    mbedtls_platform_zeroize(out_buf, out_len);
    free(out_buf);

    return (written == out_len) ? ESPM_OK : ESPM_ERR_STORE;
}

espm_err_t espm_certs_read_key(const char *name, void *buf, size_t *len)
{
    if (!name || !buf || !len)                    return ESPM_ERR_INVALID;
    if (!name_is_safe(name))                      return ESPM_ERR_INVALID;
    if (!s_key_ready || !espm_store_is_mounted()) return ESPM_ERR_INVALID;

    char path[72];
    key_path(path, sizeof(path), name);

    FILE *f = fopen(path, "rb");
    if (!f) return ESPM_ERR_NOT_FOUND;

    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    if (sz < 0) { fclose(f); return ESPM_ERR_STORE; }
    size_t fsize = (size_t)sz;
    rewind(f);

    /* Minimum: HMAC(32) + IV(16) + one AES block(16) */
    if (fsize < HMAC_LEN + IV_LEN + 16) { fclose(f); return ESPM_ERR_STORE; }

    uint8_t *enc = malloc(fsize);
    if (!enc) { fclose(f); return ESPM_ERR_ALLOC; }

    if (fread(enc, 1, fsize, f) != fsize) {
        free(enc); fclose(f); return ESPM_ERR_STORE;
    }
    fclose(f);

    /* Verify HMAC before any decryption - constant-time comparison */
    uint8_t expected_mac[HMAC_LEN];
    const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    int ret = mbedtls_md_hmac(md,
                              s_mac_key, sizeof(s_mac_key),
                              enc + HMAC_LEN, fsize - HMAC_LEN,
                              expected_mac);
    if (ret != 0) {
        mbedtls_platform_zeroize(enc, fsize);
        free(enc);
        ESP_LOGE(TAG, "HMAC computation failed");
        return ESPM_ERR_STORE;
    }

    volatile uint8_t mac_diff = 0;
    for (size_t i = 0; i < HMAC_LEN; i++) {
        mac_diff |= enc[i] ^ expected_mac[i];
    }
    if (mac_diff != 0) {
        mbedtls_platform_zeroize(enc, fsize);
        free(enc);
        ESP_LOGE(TAG, "HMAC mismatch - key file tampered");
        return ESPM_ERR_STORE;
    }

    size_t padded = fsize - HMAC_LEN - IV_LEN;
    uint8_t *plain = malloc(padded);
    if (!plain) { mbedtls_platform_zeroize(enc, fsize); free(enc); return ESPM_ERR_ALLOC; }

    uint8_t iv[IV_LEN];
    memcpy(iv, enc + HMAC_LEN, IV_LEN);

    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    mbedtls_aes_setkey_dec(&aes, s_wrap_key, 256);
    ret = mbedtls_aes_crypt_cbc(&aes, MBEDTLS_AES_DECRYPT,
                                 padded, iv, enc + HMAC_LEN + IV_LEN, plain);
    mbedtls_aes_free(&aes);
    mbedtls_platform_zeroize(enc, fsize);
    free(enc);

    if (ret != 0) {
        mbedtls_platform_zeroize(plain, padded);
        free(plain);
        ESP_LOGE(TAG, "AES decrypt failed: -0x%04x", (unsigned)-ret);
        return ESPM_ERR_STORE;
    }

    /* Validate and strip PKCS7 padding */
    uint8_t pad_byte = plain[padded - 1];
    if (pad_byte == 0 || pad_byte > 16) {
        mbedtls_platform_zeroize(plain, padded);
        free(plain);
        ESP_LOGE(TAG, "bad PKCS7 padding: 0x%02x", pad_byte);
        return ESPM_ERR_STORE;
    }
    volatile uint8_t bad = 0;
    for (uint8_t i = 1; i <= pad_byte; i++) {
        bad |= plain[padded - i] ^ pad_byte;
    }
    if (bad) {
        mbedtls_platform_zeroize(plain, padded);
        free(plain);
        ESP_LOGE(TAG, "PKCS7 padding mismatch");
        return ESPM_ERR_STORE;
    }

    size_t actual = padded - pad_byte;
    if (actual > *len) {
        mbedtls_platform_zeroize(plain, padded);
        free(plain);
        *len = actual;
        return ESPM_ERR_INVALID;
    }

    memcpy(buf, plain, actual);
    *len = actual;

    mbedtls_platform_zeroize(plain, padded);
    free(plain);
    return ESPM_OK;
}
