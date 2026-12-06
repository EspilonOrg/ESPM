/* SPDX-License-Identifier: MIT */
/*
 * espm_hw.h - Hardware-backed primitives: TRNG, eFuse, AES-128, SHA-256
 *
 * Thin wrappers over the ESP-IDF drivers (esp_random, esp_efuse_*, mbedtls).
 * They need the scheduler running (the crypto engines are locked) and are safe
 * to call from several tasks at once.
 *
 * Supported targets: every chip ESP-IDF provides the drivers for.
 */
#ifndef ESPM_HW_H
#define ESPM_HW_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── True Random Number Generator ───────────────────────────────────────
 * Returns one 32-bit sample from esp_random(). It is true entropy while the
 * radio (Wi-Fi/BLE) or the bootloader RNG feeds the pool, which holds once the
 * firmware is running. Each call returns a new sample.
 */
uint32_t espm_hw_trng(void);

/* ── eFuse queries ───────────────────────────────────────────────────────
 * Read through esp_efuse_read_field_bit().
 */

/* Returns true if secure boot is enabled in eFuse: ABS_DONE_0 on ESP32,
 * SECURE_BOOT_EN on the other chips. */
bool espm_hw_secure_boot(void);

/* Returns true if JTAG is permanently disabled via eFuse: JTAG_DISABLE on
 * ESP32; on the other chips both the pad JTAG and the USB JTAG are disabled. */
bool espm_hw_jtag_disabled(void);

/*
 * Returns the factory MAC address packed into a uint64_t.
 *
 * Byte layout (MSB first): [MAC0][MAC1][MAC2][MAC3][MAC4][MAC5][0x00][0x00]
 * i.e. the 6-byte MAC occupies bits [63:16] of the returned value.
 * The bytes are those of esp_efuse_mac_get_default(); 0 if it fails.
 */
uint64_t espm_hw_mac_raw(void);

/* ── Hardware AES-128-ECB ────────────────────────────────────────────────
 * Encrypts one 16-byte block through mbedtls (hardware engine where the chip has one).
 *   key : 16 bytes, AES-128 key
 *   in  : 16 bytes, plaintext
 *   out : 16 bytes, ciphertext (may alias in)
 *
 * Thread-safe. On an invalid argument or a driver error, out is zeroed (or
 * left alone if out itself is NULL).
 */
void espm_hw_aes_block(const uint8_t *key, const uint8_t *in, uint8_t *out);

/* ── Hardware SHA-256 ────────────────────────────────────────────────────
 * Computes SHA-256 over an arbitrary-length buffer.
 *   data : input bytes
 *   len  : length in bytes
 *   out  : 32-byte output digest
 *
 * Handles padding internally (standard FIPS 180-4). Thread-safe. data may be
 * NULL only with len 0 (digest of the empty message); otherwise, or on a driver
 * error, out is zeroed.
 */
void espm_hw_sha256(const uint8_t *data, size_t len, uint8_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ESPM_HW_H */
