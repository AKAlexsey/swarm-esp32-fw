/* zlib-compatible CRC-32 (poly 0xEDB88320 reflected, init/xorout 0xFFFFFFFF).
 * Pure C, no ESP-IDF dependency. */
#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Streaming: start with crc = 0, feed chunks, the return value is the running CRC.
 * sw_crc32_update(sw_crc32_update(0, a, na), b, nb) == sw_crc32_update(0, a||b, na+nb) */
uint32_t sw_crc32_update(uint32_t crc, const uint8_t *buf, size_t len);

static inline uint32_t sw_crc32(const uint8_t *buf, size_t len)
{
    return sw_crc32_update(0, buf, len);
}

#ifdef __cplusplus
}
#endif
