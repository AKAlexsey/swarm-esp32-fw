/* Link input parser: splits the UART byte stream into control lines and (in OTA mode) binary frames.
 * Pure C, no ESP-IDF dependency, no allocation.
 *
 * NORMAL mode  (contract section 2):
 *   - lines end in '\n' (a '\r' right before it is stripped); at most 512 bytes INCLUDING the terminator;
 *   - a longer line produces exactly one on_bad_line() and is then dropped up to and including its '\n'.
 *
 * OTA mode  (contract section 5.3; frames and control lines share one stream):
 *   - hunting: 0xA5 starts a frame, '{' starts a control line, every other byte is silently ignored;
 *   - frame:  0xA5 | seq u32 LE | len u16 LE | data[len] | crc32 u32 LE (zlib CRC over seq|len|data);
 *     a header with len == 0 or len > max_len drops only that 0xA5 and rescans the bytes already
 *     buffered (a real frame start inside is not lost);
 *   - a bad CRC calls on_frame_crc(seq); the whole frame is consumed;
 *   - a control line (starts with '{') is abandoned, silently, on a byte outside 0x20..0x7E (CR allowed),
 *     on 511 bytes without '\n', or on a gap; the offending byte is then re-examined while hunting, so
 *     binary garbage containing '{' cannot swallow the next frame;
 *   - a gap of more than SW_LP_GAP_MS between reads inside a frame or a control line discards it. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SW_LP_LINE_MAX      512   /* bytes including the terminator */
#define SW_LP_FRAME_MAX     4096  /* largest data[] the parser can hold (contract chunk upper bound) */
#define SW_LP_GAP_MS        200
#define SW_LP_FRAME_HDR     7     /* 0xA5 + seq(4) + len(2) */
#define SW_LP_FRAME_START   0xA5

typedef struct {
    /* line points to a NUL-terminated buffer valid only during the call (len excludes CR/LF). */
    void (*on_line)(void *ctx, const char *line, size_t len);
    void (*on_bad_line)(void *ctx);
    void (*on_frame)(void *ctx, uint32_t seq, const uint8_t *data, uint16_t len);
    void (*on_frame_crc)(void *ctx, uint32_t seq);
} sw_lp_cb_t;

typedef struct {
    const sw_lp_cb_t *cb;
    void     *ctx;
    bool      ota;
    uint16_t  max_len;
    int       state;
    uint32_t  last_ms;
    size_t    lbuf_n;
    size_t    fbuf_n;
    uint16_t  frame_len;
    char      lbuf[SW_LP_LINE_MAX + 1];
    uint8_t   fbuf[SW_LP_FRAME_HDR + SW_LP_FRAME_MAX + 4];
} sw_lp_t;

void sw_lp_init(sw_lp_t *lp, const sw_lp_cb_t *cb, void *ctx);
void sw_lp_set_normal(sw_lp_t *lp);                       /* also discards any partial input */
void sw_lp_set_ota(sw_lp_t *lp, uint16_t max_len);        /* max_len clamped to SW_LP_FRAME_MAX */
void sw_lp_feed(sw_lp_t *lp, const uint8_t *data, size_t n, uint32_t now_ms);
bool sw_lp_in_ota(const sw_lp_t *lp);

#ifdef __cplusplus
}
#endif
