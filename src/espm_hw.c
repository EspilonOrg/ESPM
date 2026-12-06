/* SPDX-License-Identifier: MIT */
/*
 * espm_hw.c - Hardware-backed primitives: TRNG, eFuse, AES-128-ECB, SHA-256
 *
 * Everything goes through the ESP-IDF drivers (esp_random, esp_efuse_*,
 * esp_read_mac, mbedtls). The IDF drivers enable the peripheral clocks and take
 * the hardware locks the firmware's own crypto also uses, so a module calling
 * these cannot corrupt a digest or a cipher block computed by another task.
 */
#include "espm_hw.h"
#include <string.h>

#include "esp_random.h"
#include "esp_mac.h"
#include "esp_efuse.h"
#include "esp_efuse_table.h"
#include "mbedtls/aes.h"
#include "mbedtls/sha256.h"
#include "mbedtls/platform_util.h"

/* ── TRNG ────────────────────────────────────────────────────────────────── */

uint32_t espm_hw_trng(void)
{
    return esp_random();
}

/* ── eFuse ───────────────────────────────────────────────────────────────── */

bool espm_hw_secure_boot(void)
{
#if defined(CONFIG_IDF_TARGET_ESP32)
    return esp_efuse_read_field_bit(ESP_EFUSE_ABS_DONE_0);
#else
    return esp_efuse_read_field_bit(ESP_EFUSE_SECURE_BOOT_EN);
#endif
}

bool espm_hw_jtag_disabled(void)
{
#if defined(CONFIG_IDF_TARGET_ESP32)
    return esp_efuse_read_field_bit(ESP_EFUSE_JTAG_DISABLE);
#else
    /* The pad JTAG and the USB-serial-JTAG are two separate ways in. */
    return esp_efuse_read_field_bit(ESP_EFUSE_DIS_PAD_JTAG) &&
           esp_efuse_read_field_bit(ESP_EFUSE_DIS_USB_JTAG);
#endif
}

uint64_t espm_hw_mac_raw(void)
{
    uint8_t mac[6];
    if (esp_efuse_mac_get_default(mac) != ESP_OK) {
        return 0;
    }
    uint64_t v = 0;
    for (int i = 0; i < 6; i++) {
        v |= (uint64_t)mac[i] << (56 - 8 * i);
    }
    return v;
}

/* ── AES-128-ECB ─────────────────────────────────────────────────────────── */

void espm_hw_aes_block(const uint8_t *key, const uint8_t *in, uint8_t *out)
{
    if (!out) {
        return;
    }
    if (!key || !in) {
        memset(out, 0, 16);
        return;
    }
    mbedtls_aes_context ctx;
    mbedtls_aes_init(&ctx);
    if (mbedtls_aes_setkey_enc(&ctx, key, 128) != 0 ||
        mbedtls_aes_crypt_ecb(&ctx, MBEDTLS_AES_ENCRYPT, in, out) != 0) {
        memset(out, 0, 16);
    }
    mbedtls_aes_free(&ctx);   /* zeroizes the key schedule */
}

/* ── SHA-256 ─────────────────────────────────────────────────────────────── */

void espm_hw_sha256(const uint8_t *data, size_t len, uint8_t *out)
{
    if (!out) {
        return;
    }
    static const uint8_t empty = 0;
    if (!data) {
        if (len != 0) {
            memset(out, 0, 32);
            return;
        }
        data = &empty;
    }
    if (mbedtls_sha256(data, len, out, 0) != 0) {
        memset(out, 0, 32);
    }
}
