#pragma once
#include <stddef.h>
typedef struct { int x; } mbedtls_md_info_t;
#define MBEDTLS_MD_SHA256 1
const mbedtls_md_info_t *mbedtls_md_info_from_type(int t);
int mbedtls_md_hmac(const mbedtls_md_info_t *md, const unsigned char *k, size_t kl,
                    const unsigned char *in, size_t il, unsigned char *out);
