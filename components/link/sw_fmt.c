#include "sw_fmt.h"

#include <string.h>

typedef struct {
    char  *buf;
    size_t cap;
    size_t len;
    bool   ovf;
} jw_t;

static void jw_init(jw_t *w, char *buf, size_t cap)
{
    w->buf = buf;
    w->cap = cap;
    w->len = 0;
    w->ovf = false;
}

static void jw_raw(jw_t *w, const char *s)
{
    size_t n = strlen(s);
    if (w->ovf || w->len + n > w->cap) {
        w->ovf = true;
        return;
    }
    memcpy(w->buf + w->len, s, n);
    w->len += n;
}

static void jw_ch(jw_t *w, char c)
{
    if (w->ovf || w->len + 1 > w->cap) {
        w->ovf = true;
        return;
    }
    w->buf[w->len++] = c;
}

static void jw_i64(jw_t *w, int64_t v)
{
    char tmp[24];
    size_t n = 0;
    uint64_t u = v < 0 ? (uint64_t)0 - (uint64_t)v : (uint64_t)v;
    do {
        tmp[n++] = (char)('0' + (u % 10));
        u /= 10;
    } while (u);
    if (v < 0) {
        jw_ch(w, '-');
    }
    while (n) {
        jw_ch(w, tmp[--n]);
    }
}

/* Quoted, escaped string. Escapes '"', '\\' and every byte < 0x20; bytes >= 0x80 pass through (callers
 * only hand in valid UTF-8 or ASCII). max_bytes > 0 truncates the INPUT at a UTF-8 boundary. */
static void jw_str(jw_t *w, const char *s, size_t max_bytes)
{
    static const char hex[] = "0123456789abcdef";
    size_t n = strlen(s);
    if (max_bytes && n > max_bytes) {
        n = max_bytes;
        while (n > 0 && ((uint8_t)s[n] & 0xC0) == 0x80) {   /* do not cut inside a multi-byte sequence */
            n--;
        }
    }
    jw_ch(w, '"');
    for (size_t i = 0; i < n; i++) {
        uint8_t c = (uint8_t)s[i];
        if (c == '"' || c == '\\') {
            jw_ch(w, '\\');
            jw_ch(w, (char)c);
        } else if (c < 0x20) {
            jw_raw(w, "\\u00");
            jw_ch(w, hex[c >> 4]);
            jw_ch(w, hex[c & 0xF]);
        } else {
            jw_ch(w, (char)c);
        }
    }
    jw_ch(w, '"');
}

static void jw_key(jw_t *w, const char *k)
{
    jw_ch(w, ',');
    jw_str(w, k, 0);
    jw_ch(w, ':');
}

static void jw_start(jw_t *w, const char *evt)
{
    jw_raw(w, "{\"evt\":");
    jw_str(w, evt, 0);
}

static void jw_rid(jw_t *w, int64_t rid)
{
    if (rid >= 0) {
        jw_key(w, "rid");
        jw_i64(w, rid);
    }
}

static int jw_end(jw_t *w)
{
    jw_raw(w, "}\n");
    return w->ovf ? -1 : (int)w->len;
}

static void ident_fields(jw_t *w, const sw_ident_t *id)
{
    jw_key(w, "proto"); jw_i64(w, 1);
    jw_key(w, "fw");  jw_str(w, id->fw, 0);
    jw_key(w, "sha256"); jw_str(w, id->sha256, 0);
    jw_key(w, "id"); jw_str(w, id->id, 0);
    jw_key(w, "mac"); jw_str(w, id->mac, 0);
    jw_key(w, "partition"); jw_str(w, id->partition, 0);
    jw_key(w, "ota_pending"); jw_raw(w, id->ota_pending ? "true" : "false");
}

int sw_fmt_hello(char *buf, size_t cap, const sw_ident_t *id)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "hello");
    ident_fields(&w, id);
    jw_key(&w, "reset"); jw_str(&w, id->reset, 0);
    return jw_end(&w);
}

int sw_fmt_info(char *buf, size_t cap, const sw_ident_t *id, uint32_t uptime_ms, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "info");
    ident_fields(&w, id);
    jw_key(&w, "uptime_ms"); jw_i64(&w, uptime_ms);
    jw_rid(&w, rid);
    return jw_end(&w);
}

int sw_fmt_pong(char *buf, size_t cap, uint32_t uptime_ms, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "pong");
    jw_key(&w, "uptime_ms"); jw_i64(&w, uptime_ms);
    jw_rid(&w, rid);
    return jw_end(&w);
}

int sw_fmt_id(char *buf, size_t cap, const char *id, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "id");
    jw_key(&w, "id"); jw_str(&w, id, 0);
    jw_rid(&w, rid);
    return jw_end(&w);
}

static int simple(char *buf, size_t cap, const char *evt, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, evt);
    jw_rid(&w, rid);
    return jw_end(&w);
}

int sw_fmt_rebooting(char *buf, size_t cap, int64_t rid) { return simple(buf, cap, "rebooting", rid); }
int sw_fmt_ota_ok(char *buf, size_t cap, int64_t rid) { return simple(buf, cap, "ota_ok", rid); }
int sw_fmt_ota_aborted(char *buf, size_t cap, int64_t rid) { return simple(buf, cap, "ota_aborted", rid); }
int sw_fmt_ota_confirmed(char *buf, size_t cap, int64_t rid) { return simple(buf, cap, "ota_confirmed", rid); }

int sw_fmt_error(char *buf, size_t cap, const char *reason, const char *cmd, const char *field, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "error");
    jw_key(&w, "reason"); jw_str(&w, reason, 0);
    if (cmd) {
        jw_key(&w, "cmd"); jw_str(&w, cmd, SW_FMT_CMD_ECHO_MAX);
    }
    if (field) {
        jw_key(&w, "field"); jw_str(&w, field, 0);
    }
    jw_rid(&w, rid);
    return jw_end(&w);
}

int sw_fmt_ota_ready(char *buf, size_t cap, uint32_t baud, uint32_t chunk, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "ota_ready");
    jw_key(&w, "baud"); jw_i64(&w, baud);
    jw_key(&w, "chunk"); jw_i64(&w, chunk);
    jw_rid(&w, rid);
    return jw_end(&w);
}

int sw_fmt_ota_error(char *buf, size_t cap, const char *reason, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "ota_error");
    jw_key(&w, "reason"); jw_str(&w, reason, 0);
    jw_rid(&w, rid);
    return jw_end(&w);
}

int sw_fmt_ota_ack(char *buf, size_t cap, uint32_t seq)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "ota_ack");
    jw_key(&w, "seq"); jw_i64(&w, seq);
    return jw_end(&w);
}

int sw_fmt_ota_nak(char *buf, size_t cap, uint32_t seq, const char *reason, int64_t expect)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "ota_nak");
    jw_key(&w, "seq"); jw_i64(&w, seq);
    jw_key(&w, "reason"); jw_str(&w, reason, 0);
    if (expect >= 0) {
        jw_key(&w, "expect"); jw_i64(&w, expect);
    }
    return jw_end(&w);
}
