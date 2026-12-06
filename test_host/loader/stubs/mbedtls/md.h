/* SPDX-License-Identifier: MIT */
#pragma once
/* Host stub of the two calls of mbedtls/md.h that espm_verify.c makes, with the signatures of
 * mbedTLS 3.x. The test (verify.c) defines them. espm_verify.c does not include platform_util.h
 * itself and relies on this header to bring mbedtls_platform_zeroize(), as the real md.h does. */
#include <stddef.h>
#include "mbedtls/platform_util.h"

typedef enum { MBEDTLS_MD_NONE = 0, MBEDTLS_MD_SHA256 = 6 } mbedtls_md_type_t;
typedef struct mbedtls_md_info_t mbedtls_md_info_t;

const mbedtls_md_info_t *mbedtls_md_info_from_type(mbedtls_md_type_t md_type);
int mbedtls_md_hmac(const mbedtls_md_info_t *md_info,
                    const unsigned char *key, size_t keylen,
                    const unsigned char *input, size_t ilen,
                    unsigned char *output);
