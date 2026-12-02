#pragma once
#include <stddef.h>
#include <stdint.h>

typedef struct { int live; } mbedtls_sha256_context;
void mbedtls_sha256_init(mbedtls_sha256_context *c);
int  mbedtls_sha256_starts(mbedtls_sha256_context *c, int is224);
int  mbedtls_sha256_update(mbedtls_sha256_context *c, const unsigned char *in, size_t n);
int  mbedtls_sha256_finish(mbedtls_sha256_context *c, unsigned char out[32]);
void mbedtls_sha256_free(mbedtls_sha256_context *c);
