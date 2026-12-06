/* SPDX-License-Identifier: MIT */
/*
 * ESPM - HMAC-SHA256 Signature Verification
 */
#ifndef ESPM_VERIFY_H
#define ESPM_VERIFY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include "espm_types.h"

/**
 * Derive the signing key from a master key via HKDF-SHA256 and keep it in RAM.
 * Must be called before espm_verify_blob(), and again after espm_verify_deinit().
 * The master key itself is not kept: erasing the caller's copy of it is the
 * caller's job.
 * Returns ESPM_ERR_INVALID when master_key is NULL, key_len is 0 or the
 * derivation fails; a call that fails, for its arguments or for the derivation,
 * changes nothing: the key already held, if any, stays as it was.
 */
espm_err_t espm_verify_init(const uint8_t *master_key, size_t key_len);

/**
 * Erase the derived signing key. It is the one piece of key material ESPM holds
 * once espm_verify_init() has returned, and this is the only way to remove it
 * from RAM before the board is reset.
 *
 * Until the next successful espm_verify_init():
 *  - espm_verify_blob() refuses every blob with ESPM_ERR_INVALID (key not
 *    initialised);
 *  - espm_registry_load() with verify=true refuses the module with
 *    ESPM_ERR_SIGNATURE: the registry reports every refusal by the verifier as
 *    ESPM_ERR_SIGNATURE, this one included, and does not forward the code above.
 *
 * Modules that are already loaded are not touched: a blob is verified when it is
 * loaded, never afterwards. Calling it twice is harmless. It may run while an
 * espm_verify_blob() runs on another task (a load in progress): that verification
 * ends under the key it began with, never under a key erased in the middle, and
 * the next one is refused as above.
 *
 * It does not erase the master key: do that yourself, as soon as
 * espm_verify_init() has returned. And it is not something to call right after
 * espm_verify_init(): it does not switch verification off, it leaves it on with
 * no key, so every module loaded with verify=true is refused (above) until
 * espm_verify_init() succeeds again.
 * Nothing in ESPM calls it: it is there for the integrating firmware.
 */
void espm_verify_deinit(void);

/**
 * Verify a signed blob: [32-byte HMAC][ELF data].
 * On success, *elf_out points into blob at the ELF start and
 * *elf_size_out is set to the ELF length.
 * Returns ESPM_ERR_INVALID when no key is initialised (before espm_verify_init(),
 * or after espm_verify_deinit()) or an argument is NULL, and ESPM_ERR_SIGNATURE
 * when the blob is not longer than the 32-byte HMAC, the HMAC cannot be computed
 * or it does not match.
 */
espm_err_t espm_verify_blob(const void *blob, size_t blob_size,
                            const void **elf_out, size_t *elf_size_out);

#ifdef __cplusplus
}
#endif

#endif /* ESPM_VERIFY_H */
