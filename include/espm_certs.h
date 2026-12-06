/* SPDX-License-Identifier: MIT */
/*
 * espilonRTOS - Certificate Store
 *
 * Public certificates are stored as plaintext (they are public by nature).
 * Private keys are AES-256-CBC encrypted with a wrapping key derived from
 * the device master key: HKDF(master_key, "espm-certs") → 32-byte wrap key.
 *
 * Call espm_certs_init() once, before the master key is wiped from RAM.
 * After init the master key is no longer needed.
 */
#ifndef ESPM_CERTS_H
#define ESPM_CERTS_H

#include "espm_types.h"
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Derive the certificate wrapping key from the device master key.
 *
 * Must be called while master_key is still in RAM (i.e. inside crypto_init,
 * alongside espm_verify_init). The master key is NOT stored.
 */
espm_err_t espm_certs_init(const uint8_t *master_key, size_t key_len);

/* Zeroize the derived keys and refuse key operations until the next init. */
void espm_certs_deinit(void);

/* ── Public certificates (plaintext on flash) ───────────── */

espm_err_t espm_certs_write(const char *name, const void *data, size_t len);
espm_err_t espm_certs_read (const char *name, void *buf,        size_t *len);
espm_err_t espm_certs_delete(const char *name);
bool       espm_certs_exists(const char *name);

/* ── Private keys (AES-256-CBC encrypted on flash) ──────── */

espm_err_t espm_certs_write_key(const char *name, const void *data, size_t len);
espm_err_t espm_certs_read_key (const char *name, void *buf,        size_t *len);

#endif /* ESPM_CERTS_H */
