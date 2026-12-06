#pragma once
#include <stddef.h>
#include <stdint.h>
#include "md.h"
int mbedtls_hkdf(const mbedtls_md_info_t *md, const unsigned char *salt, size_t sl,
                 const unsigned char *ikm, size_t il, const unsigned char *info, size_t infol,
                 unsigned char *okm, size_t ol);
