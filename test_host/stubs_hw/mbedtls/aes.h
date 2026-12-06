#pragma once
#include <stddef.h>
#define MBEDTLS_AES_ENCRYPT 1
typedef struct { unsigned char key[16]; int set; } mbedtls_aes_context;
void mbedtls_aes_init(mbedtls_aes_context *ctx);
void mbedtls_aes_free(mbedtls_aes_context *ctx);
int mbedtls_aes_setkey_enc(mbedtls_aes_context *ctx, const unsigned char *key, unsigned keybits);
int mbedtls_aes_crypt_ecb(mbedtls_aes_context *ctx, int mode, const unsigned char in[16], unsigned char out[16]);
