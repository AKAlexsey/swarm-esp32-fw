#include "sw_lp.h"

#include <string.h>

#include "sw_crc32.h"

enum { ST_LINE_N = 0, ST_DROP, ST_HUNT, ST_LINE_O, ST_FRAME };

static void feed_byte(sw_lp_t *lp, uint8_t b);

static void reset_buffers(sw_lp_t *lp)
{
    lp->lbuf_n = 0;
    lp->fbuf_n = 0;
    lp->frame_len = 0;
}

void sw_lp_init(sw_lp_t *lp, const sw_lp_cb_t *cb, void *ctx)
{
    memset(lp, 0, sizeof *lp);
    lp->cb = cb;
    lp->ctx = ctx;
    sw_lp_set_normal(lp);
}

void sw_lp_set_normal(sw_lp_t *lp)
{
    lp->ota = false;
    lp->state = ST_LINE_N;
    reset_buffers(lp);
}

void sw_lp_set_ota(sw_lp_t *lp, uint16_t max_len)
{
    lp->ota = true;
    lp->max_len = max_len > SW_LP_FRAME_MAX ? SW_LP_FRAME_MAX : max_len;
    lp->state = ST_HUNT;
    reset_buffers(lp);
}

bool sw_lp_in_ota(const sw_lp_t *lp)
{
    return lp->ota;
}

static void deliver_line(sw_lp_t *lp)
{
    size_t n = lp->lbuf_n;
    if (n > 0 && lp->lbuf[n - 1] == '\r') {
        n--;
    }
    lp->lbuf[n] = '\0';
    lp->lbuf_n = 0;
    /* state is already reset by the caller: the callback may switch the mode */
    lp->cb->on_line(lp->ctx, lp->lbuf, n);
}

static void feed_normal(sw_lp_t *lp, uint8_t b)
{
    if (lp->state == ST_DROP) {
        if (b == '\n') {
            lp->state = ST_LINE_N;
            lp->lbuf_n = 0;
        }
        return;
    }
    if (b == '\n') {
        deliver_line(lp);
        return;
    }
    if (lp->lbuf_n >= SW_LP_LINE_MAX - 1) {   /* 511 content bytes and no terminator yet */
        lp->state = ST_DROP;
        lp->lbuf_n = 0;
        lp->cb->on_bad_line(lp->ctx);
        return;
    }
    lp->lbuf[lp->lbuf_n++] = (char)b;
}

static bool printable(uint8_t b)
{
    return (b >= 0x20 && b <= 0x7E) || b == '\r';
}

static void feed_ota(sw_lp_t *lp, uint8_t b)
{
    switch (lp->state) {
    case ST_LINE_O:
        if (b == '\n') {
            lp->state = ST_HUNT;
            deliver_line(lp);
            return;
        }
        if (printable(b) && lp->lbuf_n < SW_LP_LINE_MAX - 1) {
            lp->lbuf[lp->lbuf_n++] = (char)b;
            return;
        }
        /* abandon silently and look at this byte again as a possible frame/line start */
        lp->state = ST_HUNT;
        lp->lbuf_n = 0;
        feed_byte(lp, b);
        return;

    case ST_FRAME:
        lp->fbuf[lp->fbuf_n++] = b;
        if (lp->fbuf_n == SW_LP_FRAME_HDR) {
            uint16_t len = (uint16_t)(lp->fbuf[5] | (lp->fbuf[6] << 8));
            if (len == 0 || len > lp->max_len) {
                uint8_t tmp[SW_LP_FRAME_HDR - 1];
                memcpy(tmp, lp->fbuf + 1, sizeof tmp);
                lp->state = ST_HUNT;
                lp->fbuf_n = 0;
                for (size_t i = 0; i < sizeof tmp; i++) {
                    feed_byte(lp, tmp[i]);
                }
                return;
            }
            lp->frame_len = len;
        }
        if (lp->fbuf_n >= SW_LP_FRAME_HDR && lp->fbuf_n == (size_t)SW_LP_FRAME_HDR + lp->frame_len + 4) {
            size_t body = SW_LP_FRAME_HDR + lp->frame_len;
            uint32_t want = (uint32_t)lp->fbuf[body] | ((uint32_t)lp->fbuf[body + 1] << 8) |
                            ((uint32_t)lp->fbuf[body + 2] << 16) | ((uint32_t)lp->fbuf[body + 3] << 24);
            uint32_t seq = (uint32_t)lp->fbuf[1] | ((uint32_t)lp->fbuf[2] << 8) |
                           ((uint32_t)lp->fbuf[3] << 16) | ((uint32_t)lp->fbuf[4] << 24);
            uint16_t len = lp->frame_len;
            bool ok = sw_crc32(lp->fbuf + 1, body - 1) == want;
            lp->state = ST_HUNT;
            lp->fbuf_n = 0;
            if (ok) {
                lp->cb->on_frame(lp->ctx, seq, lp->fbuf + SW_LP_FRAME_HDR, len);
            } else {
                lp->cb->on_frame_crc(lp->ctx, seq);
            }
        }
        return;

    default: /* ST_HUNT */
        if (b == SW_LP_FRAME_START) {
            lp->fbuf[0] = b;
            lp->fbuf_n = 1;
            lp->state = ST_FRAME;
        } else if (b == '{') {
            lp->lbuf[0] = '{';
            lp->lbuf_n = 1;
            lp->state = ST_LINE_O;
        }
        return;
    }
}

static void feed_byte(sw_lp_t *lp, uint8_t b)
{
    if (lp->ota) {
        feed_ota(lp, b);
    } else {
        feed_normal(lp, b);
    }
}

void sw_lp_feed(sw_lp_t *lp, const uint8_t *data, size_t n, uint32_t now_ms)
{
    if (n == 0) {
        return;
    }
    if (lp->ota && (lp->state == ST_FRAME || lp->state == ST_LINE_O) &&
        (uint32_t)(now_ms - lp->last_ms) > SW_LP_GAP_MS) {
        lp->state = ST_HUNT;
        reset_buffers(lp);
    }
    lp->last_ms = now_ms;
    for (size_t i = 0; i < n; i++) {
        feed_byte(lp, data[i]);
    }
}
