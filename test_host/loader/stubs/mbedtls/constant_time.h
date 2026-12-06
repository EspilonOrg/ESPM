/* SPDX-License-Identifier: MIT */
#pragma once
/* Host stub of mbedtls/constant_time.h as espm_verify.c uses it (mbedTLS 3.x signature). The
 * test (verify.c) defines mbedtls_ct_memcmp(). */
#include <stddef.h>

int mbedtls_ct_memcmp(const void *a, const void *b, size_t n);
