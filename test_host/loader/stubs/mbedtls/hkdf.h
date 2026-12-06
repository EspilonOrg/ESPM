/* SPDX-License-Identifier: MIT */
#pragma once
/* Host stub of mbedtls/hkdf.h as espm_verify.c uses it (mbedTLS 3.x signature). The test
 * (verify.c) defines mbedtls_hkdf(). */
#include <stddef.h>
#include "mbedtls/md.h"

int mbedtls_hkdf(const mbedtls_md_info_t *md,
                 const unsigned char *salt, size_t salt_len,
                 const unsigned char *ikm, size_t ikm_len,
                 const unsigned char *info, size_t info_len,
                 unsigned char *okm, size_t okm_len);
