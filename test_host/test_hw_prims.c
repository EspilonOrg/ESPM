/* SPDX-License-Identifier: MIT */
/*
 * Host test for espm_hw.c: the IDF drivers are replaced by recorders (eFuse,
 * RNG, MAC) and by OpenSSL (SHA-256, AES), so what is checked is the wiring:
 * which driver is called, with which argument, and the contract of each
 * syscall (known-answer digests/blocks, packing, NULL handling).
 * The engines' behaviour on silicon is out of reach here.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <openssl/evp.h>
#include "espm_hw.h"
#include "esp_random.h"
#include "esp_mac.h"
#include "esp_efuse_table.h"
#include "mbedtls/aes.h"
#include "mbedtls/sha256.h"

static int fails;
#define CHECK(c, msg) do { if (!(c)) { printf("  FAIL %s\n", msg); fails++; } else printf("  ok   %s\n", msg); } while (0)

/* eFuse: each field is a distinct object; the test sets which are burned. */
const esp_efuse_desc_t *ESP_EFUSE_ABS_DONE_0[1], *ESP_EFUSE_JTAG_DISABLE[1],
    *ESP_EFUSE_SECURE_BOOT_EN[1], *ESP_EFUSE_DIS_PAD_JTAG[1], *ESP_EFUSE_DIS_USB_JTAG[1];
static const esp_efuse_desc_t **burned[8];
static int nburned, bit_reads;
bool esp_efuse_read_field_bit(const esp_efuse_desc_t *f[])
{
    bit_reads++;
    for (int i = 0; i < nburned; i++) if (burned[i] == f) return true;
    return false;
}
static void burn(const esp_efuse_desc_t **f) { burned[nburned++] = f; }

static uint32_t rng_calls;
uint32_t esp_random(void) { return 0xA5000000u + rng_calls++; }
static int mac_fail;
esp_err_t esp_efuse_mac_get_default(uint8_t *m)
{
    if (mac_fail) return 1;
    static const uint8_t v[6] = {0x24, 0x6F, 0x28, 0x01, 0x02, 0x03};
    memcpy(m, v, 6);
    return 0;
}

void mbedtls_aes_init(mbedtls_aes_context *c) { memset(c, 0, sizeof *c); }
void mbedtls_aes_free(mbedtls_aes_context *c) { memset(c, 0, sizeof *c); }
static int aes_free_seen_key_zero;
int mbedtls_aes_setkey_enc(mbedtls_aes_context *c, const unsigned char *k, unsigned bits)
{
    if (bits != 128) return -1;
    memcpy(c->key, k, 16); c->set = 1; return 0;
}
int mbedtls_aes_crypt_ecb(mbedtls_aes_context *c, int mode, const unsigned char in[16], unsigned char out[16])
{
    if (mode != MBEDTLS_AES_ENCRYPT || !c->set) return -1;
    EVP_CIPHER_CTX *x = EVP_CIPHER_CTX_new(); int n = 0, m = 0;
    EVP_EncryptInit_ex(x, EVP_aes_128_ecb(), NULL, c->key, NULL);
    EVP_CIPHER_CTX_set_padding(x, 0);
    EVP_EncryptUpdate(x, out, &n, in, 16); EVP_EncryptFinal_ex(x, out + n, &m);
    EVP_CIPHER_CTX_free(x); return 0;
}
int mbedtls_sha256(const unsigned char *in, size_t n, unsigned char *out, int is224)
{
    unsigned l = 32; if (is224) return -1;
    return EVP_Digest(in, n, out, &l, EVP_sha256(), NULL) == 1 ? 0 : -1;
}

int main(void)
{
    uint8_t d[32], exp_abc[32] = {
        0xba,0x78,0x16,0xbf,0x8f,0x01,0xcf,0xea,0x41,0x41,0x40,0xde,0x5d,0xae,0x22,0x23,
        0xb0,0x03,0x61,0xa3,0x96,0x17,0x7a,0x9c,0xb4,0x10,0xff,0x61,0xf2,0x00,0x15,0xad};
    uint8_t exp_empty[32] = {
        0xe3,0xb0,0xc4,0x42,0x98,0xfc,0x1c,0x14,0x9a,0xfb,0xf4,0xc8,0x99,0x6f,0xb9,0x24,
        0x27,0xae,0x41,0xe4,0x64,0x9b,0x93,0x4c,0xa4,0x95,0x99,0x1b,0x78,0x52,0xb8,0x55};

    puts("[hw] TRNG goes through esp_random");
    uint32_t a = espm_hw_trng(), b = espm_hw_trng();
    CHECK(a == 0xA5000000u && b == 0xA5000001u && rng_calls == 2, "two calls, two esp_random samples");

    puts("[hw] eFuse queries read the IDF fields");
    CHECK(!espm_hw_secure_boot() && !espm_hw_jtag_disabled(), "nothing burned -> both false");
#ifdef CONFIG_IDF_TARGET_ESP32
    burn(ESP_EFUSE_ABS_DONE_0);
    CHECK(espm_hw_secure_boot(), "ESP32: ABS_DONE_0 burned -> secure boot");
    CHECK(!espm_hw_jtag_disabled(), "ESP32: JTAG_DISABLE clear -> jtag enabled");
    burn(ESP_EFUSE_JTAG_DISABLE);
    CHECK(espm_hw_jtag_disabled(), "ESP32: JTAG_DISABLE burned -> jtag disabled");
#else
    burn(ESP_EFUSE_SECURE_BOOT_EN);
    CHECK(espm_hw_secure_boot(), "SECURE_BOOT_EN burned -> secure boot");
    burn(ESP_EFUSE_DIS_PAD_JTAG);
    CHECK(!espm_hw_jtag_disabled(), "pad JTAG off but USB JTAG on -> jtag still reachable");
    burn(ESP_EFUSE_DIS_USB_JTAG);
    CHECK(espm_hw_jtag_disabled(), "both JTAG paths off -> jtag disabled");
#endif

    puts("[hw] MAC packing");
    CHECK(espm_hw_mac_raw() == 0x246F28010203ULL << 16, "6 bytes in bits [63:16], MSB first");
    mac_fail = 1;
    CHECK(espm_hw_mac_raw() == 0, "driver error -> 0");

    puts("[hw] AES-128-ECB (FIPS-197 C.1)");
    uint8_t key[16], pt[16], ct[16], want[16] = {
        0x69,0xc4,0xe0,0xd8,0x6a,0x7b,0x04,0x30,0xd8,0xcd,0xb7,0x80,0x70,0xb4,0xc5,0x5a};
    for (int i = 0; i < 16; i++) { key[i] = i; pt[i] = i * 0x11; }
    espm_hw_aes_block(key, pt, ct);
    CHECK(memcmp(ct, want, 16) == 0, "known-answer block");
    memcpy(ct, pt, 16); espm_hw_aes_block(key, ct, ct);
    CHECK(memcmp(ct, want, 16) == 0, "out may alias in");
    memset(ct, 0xEE, 16); espm_hw_aes_block(NULL, pt, ct);
    { uint8_t z[16] = {0}; CHECK(memcmp(ct, z, 16) == 0, "NULL key -> output zeroed"); }
    espm_hw_aes_block(key, pt, NULL);
    CHECK(1, "NULL out -> no crash");

    puts("[hw] SHA-256");
    espm_hw_sha256((const uint8_t *)"abc", 3, d);
    CHECK(memcmp(d, exp_abc, 32) == 0, "digest of 'abc'");
    espm_hw_sha256(NULL, 0, d);
    CHECK(memcmp(d, exp_empty, 32) == 0, "NULL,0 -> digest of the empty message");
    memset(d, 0xEE, 32); espm_hw_sha256(NULL, 5, d);
    { uint8_t z[32] = {0}; CHECK(memcmp(d, z, 32) == 0, "NULL,len>0 -> output zeroed"); }
    uint8_t big[1000]; memset(big, 'a', sizeof big);
    uint8_t ref[32]; unsigned l = 32; EVP_Digest(big, sizeof big, ref, &l, EVP_sha256(), NULL);
    espm_hw_sha256(big, sizeof big, d);
    CHECK(memcmp(d, ref, 32) == 0, "multi-block input");
    (void)aes_free_seen_key_zero;

    printf("%s (%d failure(s))\n", fails ? "FAIL" : "PASS", fails);
    return fails != 0;
}
