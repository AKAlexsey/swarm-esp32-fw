/* Tiny SHA-256 for the host tests and the host simulator only (the firmware uses mbedTLS). */
#pragma once
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t h[8];
    uint64_t total;
    uint8_t  buf[64];
    size_t   n;
} t_sha256_t;

void t_sha256_init(t_sha256_t *c);
void t_sha256_update(t_sha256_t *c, const uint8_t *d, size_t n);
void t_sha256_hex(t_sha256_t *c, char out[65]);
void t_sha256_oneshot_hex(const uint8_t *d, size_t n, char out[65]);
