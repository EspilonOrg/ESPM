/* SPDX-License-Identifier: MIT */
#pragma once
/* Host stub of the one call of mbedtls/platform_util.h that espm_verify.c makes. The test
 * (verify.c) defines it: it erases the buffer for real and counts the call. */
#include <stddef.h>
void mbedtls_platform_zeroize(void *buf, size_t len);
