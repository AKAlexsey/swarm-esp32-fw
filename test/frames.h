/* Helpers to build OTA frames in the tests. */
#pragma once
#include <stdint.h>
#include <string.h>

#include "sw_crc32.h"

/* returns total frame length */
static inline size_t mk_frame(uint8_t *out, uint32_t seq, const uint8_t *data, uint16_t len)
{
    size_t n = 0;
    out[n++] = 0xA5;
    for (int i = 0; i < 4; i++) out[n++] = (uint8_t)(seq >> (8 * i));
    out[n++] = (uint8_t)len;
    out[n++] = (uint8_t)(len >> 8);
    memcpy(out + n, data, len);
    n += len;
    uint32_t crc = sw_crc32(out + 1, n - 1);
    for (int i = 0; i < 4; i++) out[n++] = (uint8_t)(crc >> (8 * i));
    return n;
}
