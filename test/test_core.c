#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "frames.h"
#include "sw_cmd.h"
#include "sw_crc32.h"
#include "sw_fmt.h"
#include "sw_lp.h"
#include "sw_mj.h"
#include "sw_nvs.h"
#include "sw_otl.h"
#include "t.h"

/* ------------------------------------------------------------------ CRC-32 */
void test_crc(void)
{
    CHECK_INT(sw_crc32((const uint8_t *)"123456789", 9), 0xCBF43926u);
    CHECK_INT(sw_crc32((const uint8_t *)"", 0), 0);
    CHECK_INT(sw_crc32((const uint8_t *)"The quick brown fox jumps over the lazy dog", 43), 0x414FA339u);
    /* streaming == one shot */
    uint32_t c = sw_crc32_update(0, (const uint8_t *)"1234", 4);
    c = sw_crc32_update(c, (const uint8_t *)"56789", 5);
    CHECK_INT(c, 0xCBF43926u);
    uint8_t z[4] = {0, 0, 0, 0};
    CHECK_INT(sw_crc32(z, 4), 0x2144DF1Cu);
}

/* ------------------------------------------------------------------ line / frame parser */
typedef struct {
    int  lines, bad_lines, frames, crcs;
    char line[8][600];
    uint32_t fseq[8];
    uint16_t flen[8];
    uint8_t  fdata[8][4096];
    uint32_t cseq[8];
    int  order[32];
    int  nord;                 /* 'L' line, 'B' bad_line, 'F' frame, 'C' crc */
    sw_lp_t *lp;
    int  switch_to_ota_on_line;   /* test hook: switch mode inside the callback */
} rec_t;

static void r_line(void *ctx, const char *l, size_t n)
{
    rec_t *r = ctx;
    if (r->lines < 8) { memcpy(r->line[r->lines], l, n); r->line[r->lines][n] = 0; }
    r->lines++;
    if (r->nord < 32) r->order[r->nord++] = 'L';
    if (r->switch_to_ota_on_line) sw_lp_set_ota(r->lp, 1024);
}
static void r_bad(void *ctx) { rec_t *r = ctx; r->bad_lines++; if (r->nord < 32) r->order[r->nord++] = 'B'; }
static void r_frame(void *ctx, uint32_t seq, const uint8_t *d, uint16_t len)
{
    rec_t *r = ctx;
    if (r->frames < 8) { r->fseq[r->frames] = seq; r->flen[r->frames] = len; memcpy(r->fdata[r->frames], d, len); }
    r->frames++;
    if (r->nord < 32) r->order[r->nord++] = 'F';
}
static void r_crc(void *ctx, uint32_t seq)
{
    rec_t *r = ctx;
    if (r->crcs < 8) r->cseq[r->crcs] = seq;
    r->crcs++;
    if (r->nord < 32) r->order[r->nord++] = 'C';
}
static const sw_lp_cb_t k_rcb = { r_line, r_bad, r_frame, r_crc };

static sw_lp_t g_lp;   /* big: keep off the stack */
static rec_t g_rec;

static void lp_setup(bool ota, uint16_t maxlen)
{
    memset(&g_rec, 0, sizeof g_rec);
    sw_lp_init(&g_lp, &k_rcb, &g_rec);
    g_rec.lp = &g_lp;
    if (ota) sw_lp_set_ota(&g_lp, maxlen);
}
static void feed(const void *p, size_t n, uint32_t t) { sw_lp_feed(&g_lp, p, n, t); }
static void feed_str(const char *s, uint32_t t) { feed(s, strlen(s), t); }

static void lp_normal(void)
{
    lp_setup(false, 0);
    feed_str("{\"cmd\":\"ping\"}\n", 0);
    CHECK_INT(g_rec.lines, 1);
    CHECK_STR(g_rec.line[0], "{\"cmd\":\"ping\"}");

    lp_setup(false, 0);                              /* CRLF stripped */
    feed_str("abc\r\n", 0);
    CHECK_STR(g_rec.line[0], "abc");

    lp_setup(false, 0);                              /* split across reads */
    feed_str("{\"cmd\":", 0); feed_str("\"pi", 1); feed_str("ng\"}", 2); CHECK_INT(g_rec.lines, 0);
    feed_str("\n{\"x\":1}\n", 3);
    CHECK_INT(g_rec.lines, 2);
    CHECK_STR(g_rec.line[0], "{\"cmd\":\"ping\"}");

    lp_setup(false, 0);                              /* byte by byte */
    const char *s = "{\"a\":1}\n";
    for (size_t i = 0; i < strlen(s); i++) feed(s + i, 1, i);
    CHECK_INT(g_rec.lines, 1);

    lp_setup(false, 0);                              /* empty line is reported (the session ignores it) */
    feed_str("\n", 0);
    CHECK_INT(g_rec.lines, 1);
    CHECK_STR(g_rec.line[0], "");
}

static void lp_512_boundary(void)
{
    char big[1100];

    /* 511 content bytes + '\n' = 512 bytes: accepted */
    memset(big, 'a', 511); big[511] = '\n';
    lp_setup(false, 0); feed(big, 512, 0);
    CHECK_INT(g_rec.lines, 1); CHECK_INT(g_rec.bad_lines, 0); CHECK_INT(strlen(g_rec.line[0]), 511);

    /* 510 + CRLF = 512: accepted, CR stripped */
    memset(big, 'a', 510); big[510] = '\r'; big[511] = '\n';
    lp_setup(false, 0); feed(big, 512, 0);
    CHECK_INT(g_rec.lines, 1); CHECK_INT(g_rec.bad_lines, 0); CHECK_INT(strlen(g_rec.line[0]), 510);

    /* 512 content + '\n' = 513 bytes: one bad_line, no line, then the next line works (resync) */
    memset(big, 'a', 512); big[512] = '\n';
    lp_setup(false, 0); feed(big, 513, 0);
    CHECK_INT(g_rec.lines, 0); CHECK_INT(g_rec.bad_lines, 1);
    feed_str("{\"cmd\":\"ping\"}\n", 1);
    CHECK_INT(g_rec.lines, 1); CHECK_INT(g_rec.bad_lines, 1);
    CHECK_STR(g_rec.line[0], "{\"cmd\":\"ping\"}");

    /* very long line, delivered in pieces: exactly one bad_line; the bytes up to '\n' are dropped */
    lp_setup(false, 0);
    memset(big, 'b', 1000);
    feed(big, 1000, 0); feed(big, 1000, 1); feed_str("tail\n", 2);
    CHECK_INT(g_rec.bad_lines, 1); CHECK_INT(g_rec.lines, 0);
    feed_str("{\"x\":1}\n", 3);
    CHECK_INT(g_rec.lines, 1); CHECK_STR(g_rec.line[0], "{\"x\":1}");

    /* overlong line whose terminator never arrives, then more garbage: still one bad_line */
    lp_setup(false, 0);
    feed(big, 600, 0); feed(big, 600, 1);
    CHECK_INT(g_rec.bad_lines, 1);
}

static void lp_frames(void)
{
    uint8_t data[300], fr[400], two[800];
    for (int i = 0; i < 300; i++) data[i] = (uint8_t)(i * 7 + 1);
    size_t n = mk_frame(fr, 5, data, 300);

    lp_setup(true, 1024);                            /* good */
    feed(fr, n, 0);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.fseq[0], 5); CHECK_INT(g_rec.flen[0], 300);
    CHECK(memcmp(g_rec.fdata[0], data, 300) == 0);

    lp_setup(true, 1024);                            /* split in odd pieces, small gaps */
    feed(fr, 3, 0); feed(fr + 3, 100, 50); feed(fr + 103, n - 103, 120);
    CHECK_INT(g_rec.frames, 1);
    lp_setup(true, 1024);                            /* byte by byte */
    for (size_t i = 0; i < n; i++) feed(fr + i, 1, (uint32_t)i);
    CHECK_INT(g_rec.frames, 1);

    lp_setup(true, 1024);                            /* bad CRC: NAK-able, nothing delivered */
    fr[n - 1] ^= 0x01;
    feed(fr, n, 0);
    CHECK_INT(g_rec.frames, 0); CHECK_INT(g_rec.crcs, 1); CHECK_INT(g_rec.cseq[0], 5);
    fr[n - 1] ^= 0x01;
    feed(fr, n, 10);                                 /* the retry is fine */
    CHECK_INT(g_rec.frames, 1);

    lp_setup(true, 1024);                            /* corrupted payload byte */
    fr[20] ^= 0x40;
    feed(fr, n, 0);
    CHECK_INT(g_rec.crcs, 1); CHECK_INT(g_rec.frames, 0);
    fr[20] ^= 0x40;

    /* two frames back to back */
    size_t n2 = mk_frame(two, 6, data, 100);
    memcpy(two + n2, fr, n);
    lp_setup(true, 1024);
    feed(two, n2 + n, 0);
    CHECK_INT(g_rec.frames, 2); CHECK_INT(g_rec.fseq[0], 6); CHECK_INT(g_rec.fseq[1], 5);

    /* 0xA5 inside the payload and inside the CRC/seq must not confuse the parser */
    uint8_t d2[64];
    memset(d2, 0xA5, sizeof d2);
    n = mk_frame(fr, 0x000000A5, d2, 64);
    lp_setup(true, 1024); feed(fr, n, 0);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.fseq[0], 0xA5); CHECK(memcmp(g_rec.fdata[0], d2, 64) == 0);

    /* max-length frame at the 4096 limit */
    static uint8_t bigd[4096], bigf[4200];
    for (int i = 0; i < 4096; i++) bigd[i] = (uint8_t)i;
    n = mk_frame(bigf, 1, bigd, 4096);
    lp_setup(true, 4096); feed(bigf, n, 0);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.flen[0], 4096); CHECK(memcmp(g_rec.fdata[0], bigd, 4096) == 0);
}

static void lp_bad_len_resync(void)
{
    uint8_t data[40], real[100], in[200];
    for (int i = 0; i < 40; i++) data[i] = (uint8_t)(0x30 + i);
    size_t rn = mk_frame(real, 0, data, 40);

    /* fake 0xA5 directly before a real frame: header = A5 A5 s0 s1 s2 s3 len_lo -> len = s3 | len_lo<<8.
     * with seq 0 and len 40 that is 0x2800 > max -> only the fake byte is dropped, the real frame survives */
    lp_setup(true, 1024);
    in[0] = 0xA5;
    memcpy(in + 1, real, rn);
    feed(in, rn + 1, 0);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.fseq[0], 0); CHECK_INT(g_rec.crcs, 0);

    /* len == 0 header with a real frame starting INSIDE the 7 buffered header bytes:
     * A5 a b c [A5 00 00 ...]  -> header len = bytes 5,6 = real seq bytes 0,0 = 0 -> invalid, rescan finds it */
    lp_setup(true, 1024);
    uint8_t z[] = { 0xA5, 0x11, 0x22, 0x33 };
    memcpy(in, z, 4);
    memcpy(in + 4, real, rn);
    feed(in, rn + 4, 0);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.fseq[0], 0); CHECK_INT(g_rec.crcs, 0);

    /* a header with len > max_len is dropped; following good frame still arrives */
    lp_setup(true, 256);
    uint8_t bad[7] = { 0xA5, 1, 0, 0, 0, 0xFF, 0x0F };   /* len 4095 > 256 */
    memcpy(in, bad, 7);
    memcpy(in + 7, real, rn);
    feed(in, rn + 7, 0);
    CHECK_INT(g_rec.frames, 1);

    /* len == 0 */
    lp_setup(true, 256);
    uint8_t zero[7] = { 0xA5, 1, 0, 0, 0, 0, 0 };
    memcpy(in, zero, 7);
    memcpy(in + 7, real, rn);
    feed(in, rn + 7, 0);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.crcs, 0);
}

static void lp_gap(void)
{
    uint8_t data[100], fr[200];
    memset(data, 0x42, sizeof data);
    size_t n = mk_frame(fr, 9, data, 100);

    /* 201 ms in the middle of a frame: the partial frame is discarded; the full resend is delivered once */
    lp_setup(true, 1024);
    feed(fr, 50, 1000);
    feed(fr, n, 1201);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.crcs, 0);

    /* exactly 200 ms is still inside the frame */
    lp_setup(true, 1024);
    feed(fr, 50, 1000);
    feed(fr + 50, n - 50, 1200);
    CHECK_INT(g_rec.frames, 1);

    /* without the gap reset the leftover bytes would be eaten as the start of the next frame: prove that
     * the reset is what saves the resend (partial frame, long gap, resend -> exactly one frame) */
    lp_setup(true, 1024);
    feed(fr, 20, 0);
    feed(fr, n, 5000);
    CHECK_INT(g_rec.frames, 1);

    /* timestamps wrapping around 2^32 */
    lp_setup(true, 1024);
    feed(fr, 50, 0xFFFFFFF0u);
    feed(fr + 50, n - 50, 0x00000010u);      /* 32 ms later */
    CHECK_INT(g_rec.frames, 1);

    /* a half control line also dies on a gap */
    lp_setup(true, 1024);
    feed_str("{\"cmd\":\"ota_e", 0);
    feed_str("nd\"}\n", 500);                /* tail is just noise now */
    CHECK_INT(g_rec.lines, 0);
}

static void lp_lines_in_ota(void)
{
    uint8_t d[64], f1[100], f2[100], in[400];
    memset(d, 7, sizeof d);
    size_t n1 = mk_frame(f1, 0, d, 64), n2 = mk_frame(f2, 1, d, 64);

    /* control line between frames, shared stream */
    lp_setup(true, 1024);
    size_t k = 0;
    memcpy(in + k, f1, n1); k += n1;
    memcpy(in + k, "{\"cmd\":\"ota_end\"}\n", 18); k += 18;
    memcpy(in + k, f2, n2); k += n2;
    feed(in, k, 0);
    CHECK_INT(g_rec.frames, 2); CHECK_INT(g_rec.lines, 1);
    CHECK_STR(g_rec.line[0], "{\"cmd\":\"ota_end\"}");
    CHECK_INT(g_rec.order[0], 'F'); CHECK_INT(g_rec.order[1], 'L'); CHECK_INT(g_rec.order[2], 'F');

    /* CRLF terminated control line */
    lp_setup(true, 1024);
    feed_str("{\"cmd\":\"ota_abort\"}\r\n", 0);
    CHECK_INT(g_rec.lines, 1); CHECK_STR(g_rec.line[0], "{\"cmd\":\"ota_abort\"}");

    /* binary garbage with a '{' in it must not swallow the next frame */
    lp_setup(true, 1024);
    const uint8_t junk[] = { 0x01, 0x02, '{', 'a', 'b', 0x03, 0x00, 0xFF, '{', 'x' };
    k = 0;
    memcpy(in, junk, sizeof junk); k = sizeof junk;
    memcpy(in + k, f1, n1); k += n1;
    feed(in, k, 0);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.lines, 0);

    /* '{' + printable noise, then the frame start 0xA5 right away: the line is abandoned on 0xA5 */
    lp_setup(true, 1024);
    k = 0;
    memcpy(in, "{abc", 4); k = 4;
    memcpy(in + k, f1, n1); k += n1;
    feed(in, k, 0);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.lines, 0);

    /* '{' noise, a gap, then a real frame */
    lp_setup(true, 1024);
    feed_str("{abc", 0);
    feed(f1, n1, 300);
    CHECK_INT(g_rec.frames, 1);

    /* an unterminated line of 600 printable bytes is abandoned silently; the frame after it is fine */
    lp_setup(true, 1024);
    static uint8_t longl[700];
    memset(longl, 'x', sizeof longl); longl[0] = '{';
    feed(longl, 600, 0);
    feed(f1, n1, 1);
    CHECK_INT(g_rec.frames, 1); CHECK_INT(g_rec.lines, 0); CHECK_INT(g_rec.bad_lines, 0);

    /* noise without frame starts / newlines produces nothing at all */
    lp_setup(true, 1024);
    srand(7);
    static uint8_t noise[5000];
    for (size_t i = 0; i < sizeof noise; i++) {
        uint8_t b;
        do { b = (uint8_t)rand(); } while (b == 0xA5 || b == '\n');
        noise[i] = b;
    }
    for (size_t i = 0; i < sizeof noise; i += 50) feed(noise + i, 50, (uint32_t)i);
    CHECK_INT(g_rec.lines, 0); CHECK_INT(g_rec.bad_lines, 0); CHECK_INT(g_rec.frames, 0); CHECK_INT(g_rec.crcs, 0);

    /* noise with newlines and '{': lines that complete are delivered (the JSON layer rejects them), and
     * the count stays far below the number of newlines because binary bytes abandon the line */
    lp_setup(true, 1024);
    int newlines = 0;
    for (size_t i = 0; i < sizeof noise; i++) {
        uint8_t b = (uint8_t)rand();
        if (b == 0xA5) b = 0x11;
        if (i % 7 == 0) b = '{';
        if (i % 11 == 0) { b = '\n'; newlines++; }
        noise[i] = b;
    }
    feed(noise, sizeof noise, 0);
    CHECK(g_rec.lines <= newlines / 4);

    /* mode switch from inside the callback: bytes after the command line in the same read are frames */
    lp_setup(false, 0);
    g_rec.switch_to_ota_on_line = 1;
    k = 0;
    memcpy(in, "{\"cmd\":\"ota_begin\"}\n", 20); k = 20;
    memcpy(in + k, f1, n1); k += n1;
    feed(in, k, 0);
    CHECK_INT(g_rec.lines, 1); CHECK_INT(g_rec.frames, 1);
}

void test_lp(void)
{
    lp_normal();
    lp_512_boundary();
    lp_frames();
    lp_bad_len_resync();
    lp_gap();
    lp_lines_in_ota();
}

/* ------------------------------------------------------------------ JSON + command validation */
static sw_mj_doc_t g_doc;

static sw_perr_kind_t parse(const char *line, sw_cmd_t *c, sw_perr_t *e)
{
    return sw_cmd_parse(&g_doc, line, strlen(line), c, e);
}

static void mj_basic(void)
{
    sw_mj_doc_t *d = &g_doc;
    CHECK_INT(sw_mj_parse(d, "{}", 2), SW_MJ_OK);
    const char *uni = " { \"a\" : 1 , \"b\":\"x\\n\\u00e9\\ud83d\\ude00\" } ";
    CHECK_INT(sw_mj_parse(d, uni, strlen(uni)), SW_MJ_OK);
    const sw_mj_field_t *b = sw_mj_find(d, "b");
    CHECK(b && b->type == SW_MJ_STR);
    CHECK_STR(b->s, "x\n\xc3\xa9\xf0\x9f\x98\x80");
    CHECK_INT(sw_mj_find(d, "a")->i, 1);

    const char *bad[] = { "", "{", "}", "{\"a\"}", "{\"a\":}", "{\"a\":1,}", "{\"a\":1} x", "{a:1}", "{'a':1}",
        "{\"a\":01}", "{\"a\":1.}", "{\"a\":-}", "{\"a\":\"\\x\"}", "{\"a\":\"\\u12\"}", "{\"a\":\"\\ud800\"}",
        "{\"a\":\"\\udc00\"}", "{\"a\":\"\\u0000\"}", "{\"a\":tru}", "{\"a\":nul}", "{\"a\":[1,]}", "{\"a\":\"\x01\"}",
        "{\"a\":\"\xff\"}", "{\"a\":\"\xc0\x80\"}", "{\"a\":\"\xed\xa0\x80\"}", "{\"a\" 1}", "{\"a\":1 \"b\":2}" };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        sw_mj_err_t r = sw_mj_parse(d, bad[i], strlen(bad[i]));
        if (r == SW_MJ_OK) printf("  accepted: %s\n", bad[i]);
        CHECK(r != SW_MJ_OK);
    }
    CHECK_INT(sw_mj_parse(d, "[]", 2), SW_MJ_ERR_NOT_OBJECT);
    CHECK_INT(sw_mj_parse(d, "5", 1), SW_MJ_ERR_NOT_OBJECT);
    CHECK_INT(sw_mj_parse(d, "\"x\"", 3), SW_MJ_ERR_NOT_OBJECT);

    /* nested values are validated and skipped; depth is bounded */
    const char *n1 = "{\"a\":{\"b\":[1,2,{\"c\":null}]},\"cmd\":\"ping\"}";
    CHECK_INT(sw_mj_parse(d, n1, strlen(n1)), SW_MJ_OK);
    CHECK_STR(sw_mj_find(d, "cmd")->s, "ping");
    const char *deep = "{\"a\":[[[[[[[[[[1]]]]]]]]]]}";
    CHECK_INT(sw_mj_parse(d, deep, strlen(deep)), SW_MJ_ERR_SYNTAX);

    /* ints: saturation, floats are not ints, duplicate keys -> last wins */
    const char *n2 = "{\"i\":99999999999999999999,\"j\":-5,\"f\":1.5,\"e\":1e3,\"k\":1,\"k\":2,\"m\":-9223372036854775808}";
    CHECK_INT(sw_mj_parse(d, n2, strlen(n2)), SW_MJ_OK);
    CHECK(sw_mj_find(d, "i")->type == SW_MJ_INT && sw_mj_find(d, "i")->ovf);
    CHECK_INT(sw_mj_find(d, "j")->i, -5);
    CHECK(sw_mj_find(d, "f")->type == SW_MJ_NUM);
    CHECK(sw_mj_find(d, "e")->type == SW_MJ_NUM);
    CHECK_INT(sw_mj_find(d, "k")->i, 2);
    CHECK(!sw_mj_find(d, "m")->ovf);
}

static void cmd_ok(void)
{
    sw_cmd_t c; sw_perr_t e;
    CHECK_INT(parse("{\"cmd\":\"ping\"}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.kind, SW_CMD_PING); CHECK_INT(c.rid, -1);
    CHECK_INT(parse("{\"cmd\":\"info\",\"rid\":0}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.kind, SW_CMD_INFO); CHECK_INT(c.rid, 0);
    CHECK_INT(parse("{\"rid\":2147483647,\"cmd\":\"reboot\"}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.kind, SW_CMD_REBOOT); CHECK_INT(c.rid, 2147483647LL);
    CHECK_INT(parse("{\"cmd\":\"ota_end\"}", &c, &e), SW_PERR_NONE); CHECK_INT(c.kind, SW_CMD_OTA_END);
    CHECK_INT(parse("{\"cmd\":\"ota_abort\"}", &c, &e), SW_PERR_NONE); CHECK_INT(c.kind, SW_CMD_OTA_ABORT);
    CHECK_INT(parse("{\"cmd\":\"ota_confirm\"}", &c, &e), SW_PERR_NONE); CHECK_INT(c.kind, SW_CMD_OTA_CONFIRM);
    /* unknown extra fields and a leading space are fine */
    CHECK_INT(parse(" {\"cmd\":\"ping\",\"zzz\":[1,{\"a\":2}]}", &c, &e), SW_PERR_NONE);
    CHECK_INT(parse("{\"cmd\":\"set_id\",\"id\":\"DRONE_1\",\"rid\":7}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.kind, SW_CMD_SET_ID); CHECK_STR(c.id, "DRONE_1"); CHECK_INT(c.rid, 7);
    CHECK_INT(parse("{\"cmd\":\"set_id\",\"id\":\"0123456789ABCDEF\"}", &c, &e), SW_PERR_NONE);
    CHECK_INT(parse("{\"cmd\":\"set_id\",\"id\":\"A\"}", &c, &e), SW_PERR_NONE);

    const char *sha = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855";
    char line[300];
    snprintf(line, sizeof line, "{\"cmd\":\"ota_begin\",\"size\":123456,\"sha256\":\"%s\",\"baud\":460800,\"chunk\":1024,\"rid\":3}", sha);
    CHECK_INT(parse(line, &c, &e), SW_PERR_NONE);
    CHECK_INT(c.kind, SW_CMD_OTA_BEGIN); CHECK_INT(c.size, 123456); CHECK_STR(c.sha256, sha);
    CHECK_INT(c.baud, 460800); CHECK_INT(c.chunk, 1024); CHECK_INT(c.rid, 3);
}

static int bad_arg_field(const char *line, const char *field)
{
    sw_cmd_t c; sw_perr_t e;
    sw_perr_kind_t k = parse(line, &c, &e);
    if (k != SW_PERR_BAD_ARG || !e.field || strcmp(e.field, field) != 0) {
        printf("  line: %s -> kind %d field %s\n", line, k, e.field ? e.field : "(null)");
        return 0;
    }
    return 1;
}

static void cmd_errors(void)
{
    sw_cmd_t c; sw_perr_t e;

    /* rid: wrong type / range -> bad_arg rid, the command is NOT executed */
    CHECK(bad_arg_field("{\"cmd\":\"ping\",\"rid\":\"1\"}", "rid"));
    CHECK(bad_arg_field("{\"cmd\":\"ping\",\"rid\":-1}", "rid"));
    CHECK(bad_arg_field("{\"cmd\":\"ping\",\"rid\":2147483648}", "rid"));
    CHECK(bad_arg_field("{\"cmd\":\"ping\",\"rid\":1.5}", "rid"));
    CHECK(bad_arg_field("{\"cmd\":\"ping\",\"rid\":null}", "rid"));
    CHECK(bad_arg_field("{\"cmd\":\"ping\",\"rid\":true}", "rid"));
    CHECK(bad_arg_field("{\"cmd\":\"ping\",\"rid\":99999999999999999999999}", "rid"));
    CHECK(bad_arg_field("{\"cmd\":\"reboot\",\"rid\":[1]}", "rid"));

    /* cmd missing / wrong type */
    CHECK(bad_arg_field("{}", "cmd"));
    CHECK(bad_arg_field("{\"rid\":1}", "cmd"));
    CHECK(bad_arg_field("{\"cmd\":5}", "cmd"));
    CHECK(bad_arg_field("{\"cmd\":null}", "cmd"));
    CHECK(bad_arg_field("{\"cmd\":[\"ping\"]}", "cmd"));
    CHECK_INT(parse("{\"cmd\":5,\"rid\":9}", &c, &e), SW_PERR_BAD_ARG);
    CHECK_INT(e.rid, 9); CHECK(!e.has_cmd);

    /* not JSON / not an object */
    CHECK_INT(parse("hello", &c, &e), SW_PERR_BAD_JSON);
    CHECK_INT(parse("[]", &c, &e), SW_PERR_BAD_JSON);
    CHECK_INT(parse("5", &c, &e), SW_PERR_BAD_JSON);
    CHECK_INT(parse("\"cmd\"", &c, &e), SW_PERR_BAD_JSON);
    CHECK_INT(parse("{\"cmd\":\"ping\"", &c, &e), SW_PERR_BAD_JSON);
    CHECK_INT(parse("null", &c, &e), SW_PERR_BAD_JSON);

    /* unknown cmd, with rid kept for the reply */
    CHECK_INT(parse("{\"cmd\":\"fly\",\"rid\":4}", &c, &e), SW_PERR_UNKNOWN_CMD);
    CHECK_STR(e.cmd, "fly"); CHECK_INT(e.rid, 4);
    CHECK_INT(parse("{\"cmd\":\"PING\"}", &c, &e), SW_PERR_UNKNOWN_CMD);   /* case sensitive */
    CHECK_INT(parse("{\"cmd\":\"\"}", &c, &e), SW_PERR_UNKNOWN_CMD);

    /* set_id */
    CHECK(bad_arg_field("{\"cmd\":\"set_id\"}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":5}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":null}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":\"\"}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":\"drone_1\"}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":\"DRONE-1\"}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":\"DRONE 1\"}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":\"01234567890123456\"}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":\"D\\u00c9\"}", "id"));
    CHECK(bad_arg_field("{\"cmd\":\"set_id\",\"id\":\"A\\n\"}", "id"));

    /* ota_begin: every field */
    const char *sha = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855";
    char line[400];
#define BEGIN(size, shaf, baud, chunk) (snprintf(line, sizeof line, \
    "{\"cmd\":\"ota_begin\",\"size\":%s,\"sha256\":%s,\"baud\":%s,\"chunk\":%s}", size, shaf, baud, chunk), line)
    char good[80]; snprintf(good, sizeof good, "\"%s\"", sha);
    CHECK_INT(parse(BEGIN("1000", good, "115200", "256"), &c, &e), SW_PERR_NONE);
    CHECK_INT(parse(BEGIN("1000", good, "921600", "4096"), &c, &e), SW_PERR_NONE);
    CHECK(bad_arg_field(BEGIN("\"1000\"", good, "115200", "256"), "size"));
    CHECK(bad_arg_field(BEGIN("1000.0", good, "115200", "256"), "size"));
    CHECK(bad_arg_field(BEGIN("null", good, "115200", "256"), "size"));
    CHECK(bad_arg_field(BEGIN("1000", "5", "115200", "256"), "sha256"));
    CHECK(bad_arg_field(BEGIN("1000", "\"ABC\"", "115200", "256"), "sha256"));
    { char up[80]; snprintf(up, sizeof up, "\"%s\"", "E3B0C44298FC1C149AFBF4C8996FB92427AE41E4649B934CA495991B7852B855");
      CHECK(bad_arg_field(BEGIN("1000", up, "115200", "256"), "sha256")); }
    { char sh[80]; snprintf(sh, sizeof sh, "\"%.63s\"", sha); CHECK(bad_arg_field(BEGIN("1000", sh, "115200", "256"), "sha256")); }
    { char sh[80]; snprintf(sh, sizeof sh, "\"%sa\"", sha); CHECK(bad_arg_field(BEGIN("1000", sh, "115200", "256"), "sha256")); }
    { char sh[80]; snprintf(sh, sizeof sh, "\"%.63sg\"", sha); CHECK(bad_arg_field(BEGIN("1000", sh, "115200", "256"), "sha256")); }
    CHECK(bad_arg_field(BEGIN("1000", good, "\"115200\"", "256"), "baud"));
    CHECK(bad_arg_field(BEGIN("1000", good, "115200.5", "256"), "baud"));
    CHECK(bad_arg_field(BEGIN("1000", good, "115200", "255"), "chunk"));
    CHECK(bad_arg_field(BEGIN("1000", good, "115200", "4097"), "chunk"));
    CHECK(bad_arg_field(BEGIN("1000", good, "115200", "\"256\""), "chunk"));
    CHECK(bad_arg_field("{\"cmd\":\"ota_begin\"}", "size"));
    CHECK(bad_arg_field("{\"cmd\":\"ota_begin\",\"size\":5}", "sha256"));
    snprintf(line, sizeof line, "{\"cmd\":\"ota_begin\",\"size\":5,\"sha256\":\"%s\"}", sha);
    CHECK(bad_arg_field(line, "baud"));
    snprintf(line, sizeof line, "{\"cmd\":\"ota_begin\",\"size\":5,\"sha256\":\"%s\",\"baud\":9600}", sha);
    CHECK(bad_arg_field(line, "chunk"));
    /* out-of-range size / low baud are NOT bad_arg: the OTA layer answers ota_error size / baud */
    CHECK_INT(parse(BEGIN("0", good, "115200", "256"), &c, &e), SW_PERR_NONE);
    CHECK_INT(parse(BEGIN("-4", good, "115200", "256"), &c, &e), SW_PERR_NONE);
    CHECK_INT(parse(BEGIN("1000", good, "9600", "256"), &c, &e), SW_PERR_NONE);
}

static void cmd_echo(void)
{
    sw_cmd_t c; sw_perr_t e;
    char buf[SW_MSG_MAX];

    /* escaping of an unknown name: quotes, backslash, newline, control char, unicode */
    const char *line = "{\"cmd\":\"a\\\"b\\\\c\\nd\\u0001\\u00e9\",\"rid\":12}";
    CHECK_INT(parse(line, &c, &e), SW_PERR_UNKNOWN_CMD);
    int n = sw_fmt_error(buf, sizeof buf, "unknown_cmd", e.cmd, NULL, e.rid);
    CHECK(n > 0);
    buf[n] = 0;
    /* \n is emitted as \u000a by the writer; compare the exact string */
    CHECK_STR(buf, "{\"evt\":\"error\",\"reason\":\"unknown_cmd\",\"cmd\":\"a\\\"b\\\\c\\u000ad\\u0001\xc3\xa9\",\"rid\":12}\n");

    /* every reply must stay <= 512 bytes even for the worst name: 480 control characters */
    static char big[4096];
    size_t k = 0;
    k += (size_t)snprintf(big + k, sizeof big - k, "{\"cmd\":\"");
    for (int i = 0; i < 480; i++) k += (size_t)snprintf(big + k, sizeof big - k, "\\u0001");
    k += (size_t)snprintf(big + k, sizeof big - k, "\"}");
    /* the line itself (2900 bytes) can never arrive through the line splitter, but the writer must still be
     * safe: 480 control characters are truncated to 64 input bytes -> 64 * 6 escaped bytes, reply <= 512 */
    CHECK_INT(sw_cmd_parse(&g_doc, big, k, &c, &e), SW_PERR_UNKNOWN_CMD);
    n = sw_fmt_error(buf, sizeof buf, "unknown_cmd", e.cmd, NULL, 2147483647);
    CHECK(n > 0 && n <= 512);

    char name[470];
    memset(name, 'x', 469); name[469] = 0;
    snprintf(big, sizeof big, "{\"cmd\":\"%s\",\"rid\":2147483647}", name);
    CHECK_INT(parse(big, &c, &e), SW_PERR_UNKNOWN_CMD);
    n = sw_fmt_error(buf, sizeof buf, "unknown_cmd", e.cmd, NULL, e.rid);
    CHECK(n > 0 && n <= 512);

    /* 200 two-byte characters: truncated at a character boundary, still valid UTF-8, <= 512 */
    k = 0;
    k += (size_t)snprintf(big + k, sizeof big - k, "{\"cmd\":\"");
    for (int i = 0; i < 100; i++) { big[k++] = (char)0xC3; big[k++] = (char)0xA9; }
    k += (size_t)snprintf(big + k, sizeof big - k, "\"}");
    CHECK_INT(sw_cmd_parse(&g_doc, big, k, &c, &e), SW_PERR_UNKNOWN_CMD);
    n = sw_fmt_error(buf, sizeof buf, "unknown_cmd", e.cmd, NULL, e.rid);
    CHECK(n > 0 && n <= 512);
    buf[n] = 0;
    CHECK(strstr(buf, "\xc3\xa9\"}") != NULL);
    sw_mj_doc_t d2;
    CHECK_INT(sw_mj_parse(&d2, buf, (size_t)n - 1), SW_MJ_OK);          /* the reply parses back */
}

void test_mj_cmd(void)
{
    mj_basic();
    cmd_ok();
    cmd_errors();
    cmd_echo();
}

/* ------------------------------------------------------------------ writers */
void test_fmt(void)
{
    char b[SW_MSG_MAX + 16];
    sw_ident_t id;
    memset(&id, 0, sizeof id);
    strcpy(id.fw, "a1b2c3d-dirty"); strcpy(id.sha256, "ab"); strcpy(id.id, "DRONE_1");
    strcpy(id.mac, "AA:BB:CC:DD:EE:FF"); strcpy(id.partition, "ota_1"); id.ota_pending = true; strcpy(id.reset, "poweron"); id.mesh = true;

    int n = sw_fmt_hello(b, sizeof b, &id); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"hello\",\"proto\":2,\"caps\":[\"ota\",\"mesh\"],\"fw\":\"a1b2c3d-dirty\",\"sha256\":\"ab\",\"id\":\"DRONE_1\","
                 "\"mac\":\"AA:BB:CC:DD:EE:FF\",\"partition\":\"ota_1\",\"ota_pending\":true,\"reset\":\"poweron\"}\n");
    n = sw_fmt_info(b, sizeof b, &id, 1234, 5); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"info\",\"proto\":2,\"caps\":[\"ota\",\"mesh\"],\"fw\":\"a1b2c3d-dirty\",\"sha256\":\"ab\",\"id\":\"DRONE_1\","
                 "\"mac\":\"AA:BB:CC:DD:EE:FF\",\"partition\":\"ota_1\",\"ota_pending\":true,\"uptime_ms\":1234,\"rid\":5}\n");
    id.mesh = false;                                             /* the radio did not come up: caps [ota], nothing else changes */
    n = sw_fmt_hello(b, sizeof b, &id); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"hello\",\"proto\":2,\"caps\":[\"ota\"],\"fw\":\"a1b2c3d-dirty\",\"sha256\":\"ab\",\"id\":\"DRONE_1\","
                 "\"mac\":\"AA:BB:CC:DD:EE:FF\",\"partition\":\"ota_1\",\"ota_pending\":true,\"reset\":\"poweron\"}\n");
    n = sw_fmt_info(b, sizeof b, &id, 1234, 5); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"info\",\"proto\":2,\"caps\":[\"ota\"],\"fw\":\"a1b2c3d-dirty\",\"sha256\":\"ab\",\"id\":\"DRONE_1\","
                 "\"mac\":\"AA:BB:CC:DD:EE:FF\",\"partition\":\"ota_1\",\"ota_pending\":true,\"uptime_ms\":1234,\"rid\":5}\n");
    id.mesh = true;
    n = sw_fmt_pong(b, sizeof b, 42, -1); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"pong\",\"uptime_ms\":42}\n");
    n = sw_fmt_pong(b, sizeof b, 4294967295u, 0); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"pong\",\"uptime_ms\":4294967295,\"rid\":0}\n");
    n = sw_fmt_id(b, sizeof b, "DRONE_1", 9); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"id\",\"id\":\"DRONE_1\",\"rid\":9}\n");
    n = sw_fmt_rebooting(b, sizeof b, -1); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"rebooting\"}\n");
    n = sw_fmt_error(b, sizeof b, "bad_arg", "set_id", "id", 3); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"error\",\"reason\":\"bad_arg\",\"cmd\":\"set_id\",\"field\":\"id\",\"rid\":3}\n");
    n = sw_fmt_error(b, sizeof b, "bad_json", NULL, NULL, -1); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"error\",\"reason\":\"bad_json\"}\n");
    n = sw_fmt_ota_ready(b, sizeof b, 460800, 1024, 2); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"ota_ready\",\"baud\":460800,\"chunk\":1024,\"rid\":2}\n");
    n = sw_fmt_ota_error(b, sizeof b, "sha256", -1); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"ota_error\",\"reason\":\"sha256\"}\n");
    n = sw_fmt_ota_ack(b, sizeof b, 7); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"ota_ack\",\"seq\":7}\n");
    n = sw_fmt_ota_nak(b, sizeof b, 7, "seq", 5); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"ota_nak\",\"seq\":7,\"reason\":\"seq\",\"expect\":5}\n");
    n = sw_fmt_ota_nak(b, sizeof b, 7, "crc", -1); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"ota_nak\",\"seq\":7,\"reason\":\"crc\"}\n");
    n = sw_fmt_ota_ok(b, sizeof b, -1); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"ota_ok\"}\n");
    n = sw_fmt_ota_aborted(b, sizeof b, 1); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"ota_aborted\",\"rid\":1}\n");
    n = sw_fmt_ota_confirmed(b, sizeof b, -1); b[n] = 0;
    CHECK_STR(b, "{\"evt\":\"ota_confirmed\"}\n");

    /* capacity: never write past cap, report failure */
    char tiny[20];
    memset(tiny, 'Z', sizeof tiny);
    n = sw_fmt_hello(tiny, 10, &id);
    CHECK_INT(n, -1);
    CHECK(tiny[10] == 'Z' && tiny[19] == 'Z');
}

/* ------------------------------------------------------------------ OTA decisions, id, baud */
void test_nvs_policy(void)
{
    CHECK(sw_nvs_wipe_allowed(0x110d));          /* ESP_ERR_NVS_NO_FREE_PAGES */
    CHECK(sw_nvs_wipe_allowed(0x1110));          /* ESP_ERR_NVS_NEW_VERSION_FOUND */
    CHECK(!sw_nvs_wipe_allowed(0));              /* ESP_OK */
    CHECK(!sw_nvs_wipe_allowed(-1));             /* ESP_FAIL */
    CHECK(!sw_nvs_wipe_allowed(0x101));          /* ESP_ERR_NO_MEM */
    CHECK(!sw_nvs_wipe_allowed(0x102));          /* ESP_ERR_INVALID_ARG */
    CHECK(!sw_nvs_wipe_allowed(0x103));          /* ESP_ERR_INVALID_STATE */
    CHECK(!sw_nvs_wipe_allowed(0x1101));         /* NVS_NOT_INITIALIZED */
    CHECK(!sw_nvs_wipe_allowed(0x1102));         /* NVS_NOT_FOUND */
    CHECK(!sw_nvs_wipe_allowed(0x110b));         /* NVS_INVALID_STATE */
    CHECK(!sw_nvs_wipe_allowed(0x110f));         /* NVS_PART_NOT_FOUND (bad partition table) */
    CHECK(!sw_nvs_wipe_allowed(0x1111));         /* XTS_ENCR_FAILED */
    CHECK(!sw_nvs_wipe_allowed(0x1119));         /* WRONG_ENCRYPTION */
    CHECK(!sw_nvs_wipe_allowed(0x110c));         /* neighbours of the two allowed codes */
    CHECK(!sw_nvs_wipe_allowed(0x110e));
}

void test_otl(void)
{
    uint32_t b;
    CHECK(sw_otl_select_baud(115200, &b) && b == 115200);
    CHECK(sw_otl_select_baud(230400, &b) && b == 230400);
    CHECK(sw_otl_select_baud(460800, &b) && b == 460800);
    CHECK(sw_otl_select_baud(921600, &b) && b == 921600);
    CHECK(sw_otl_select_baud(300000, &b) && b == 230400);
    CHECK(sw_otl_select_baud(500000, &b) && b == 460800);
    CHECK(sw_otl_select_baud(1000000, &b) && b == 921600);
    CHECK(sw_otl_select_baud(3000000, &b) && b == 921600);
    CHECK(sw_otl_select_baud(INT64_MAX, &b) && b == 921600);
    CHECK(sw_otl_select_baud(230399, &b) && b == 115200);
    CHECK(!sw_otl_select_baud(115199, &b));
    CHECK(!sw_otl_select_baud(9600, &b));
    CHECK(!sw_otl_select_baud(0, &b));
    CHECK(!sw_otl_select_baud(-1, &b));

    CHECK(sw_id_valid("DRONE_1")); CHECK(sw_id_valid("A")); CHECK(sw_id_valid("0123456789ABCDEF"));
    CHECK(sw_id_valid("_")); CHECK(sw_id_valid("Z9_"));
    CHECK(!sw_id_valid("")); CHECK(!sw_id_valid("01234567890123456")); CHECK(!sw_id_valid("a"));
    CHECK(!sw_id_valid("DRONE-1")); CHECK(!sw_id_valid("DRONE 1")); CHECK(!sw_id_valid("DRONE\n"));
    CHECK(!sw_id_valid("DR\xc3\x89")); CHECK(!sw_id_valid("@")); CHECK(!sw_id_valid("["));

    CHECK(sw_otl_is_hex64("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"));
    CHECK(!sw_otl_is_hex64("E3B0C44298FC1C149AFBF4C8996FB92427AE41E4649B934CA495991B7852B855"));
    CHECK(!sw_otl_is_hex64("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b85"));
    CHECK(!sw_otl_is_hex64("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b8555"));
    CHECK(!sw_otl_is_hex64(""));

    sw_otl_params_t p;
    const uint32_t part = 0x1F0000;
    CHECK_INT(sw_otl_check_begin(1, part, 115200, 256, &p), SW_OTL_BEGIN_OK);
    CHECK_INT(sw_otl_check_begin(part, part, 921600, 4096, &p), SW_OTL_BEGIN_OK);
    CHECK_INT(p.size, part); CHECK_INT(p.baud, 921600); CHECK_INT(p.chunk, 4096);
    CHECK_INT(sw_otl_check_begin(part + 1, part, 115200, 256, &p), SW_OTL_BEGIN_SIZE);
    CHECK_INT(sw_otl_check_begin(0, part, 115200, 256, &p), SW_OTL_BEGIN_SIZE);
    CHECK_INT(sw_otl_check_begin(-1, part, 115200, 256, &p), SW_OTL_BEGIN_SIZE);
    CHECK_INT(sw_otl_check_begin(INT64_MAX, part, 115200, 256, &p), SW_OTL_BEGIN_SIZE);
    CHECK_INT(sw_otl_check_begin(100, part, 9600, 256, &p), SW_OTL_BEGIN_BAUD);
    CHECK_INT(sw_otl_check_begin(0, part, 9600, 256, &p), SW_OTL_BEGIN_SIZE);     /* size is checked first */
    CHECK_INT(sw_otl_check_begin(100, part, 700000, 1024, &p), SW_OTL_BEGIN_OK);
    CHECK_INT(p.baud, 460800); CHECK_INT(p.chunk, 1024);

    /* frame decisions: 1000-byte image, chunk 256 -> 256,256,256,232 */
    sw_otl_xfer_t x;
    sw_otl_start(&x, 1000, 256);
    CHECK_INT(sw_otl_decide(&x, 0, 256), SW_OTL_WRITE);
    CHECK_INT(sw_otl_decide(&x, 1, 256), SW_OTL_NAK_SEQ);          /* skipped ahead */
    CHECK_INT(sw_otl_decide(&x, 0xFFFFFFFFu, 256), SW_OTL_NAK_SEQ);
    CHECK_INT(sw_otl_decide(&x, 0, 100), SW_OTL_FATAL_SIZE);       /* short non-last frame */
    CHECK_INT(sw_otl_decide(&x, 0, 257), SW_OTL_FATAL_SIZE);
    sw_otl_advance(&x, 256);
    CHECK_INT(sw_otl_decide(&x, 0, 256), SW_OTL_REACK);            /* ACK again, no rewrite */
    CHECK_INT(sw_otl_decide(&x, 1, 256), SW_OTL_WRITE);
    CHECK_INT(sw_otl_decide(&x, 2, 256), SW_OTL_NAK_SEQ);
    sw_otl_advance(&x, 256);
    CHECK_INT(sw_otl_decide(&x, 2, 256), SW_OTL_WRITE);
    CHECK_INT(sw_otl_decide(&x, 0, 256), SW_OTL_NAK_SEQ);          /* two behind: NAK, not re-ACK */
    sw_otl_advance(&x, 256);
    CHECK_INT(sw_otl_decide(&x, 3, 256), SW_OTL_FATAL_SIZE);       /* full chunk would exceed the total */
    CHECK_INT(sw_otl_decide(&x, 3, 233), SW_OTL_FATAL_SIZE);
    CHECK_INT(sw_otl_decide(&x, 3, 100), SW_OTL_FATAL_SIZE);       /* short but not the exact remainder */
    CHECK_INT(sw_otl_decide(&x, 3, 232), SW_OTL_WRITE);
    sw_otl_advance(&x, 232);
    CHECK_INT(x.received, 1000);
    CHECK_INT(sw_otl_decide(&x, 4, 1), SW_OTL_FATAL_SIZE);         /* nothing may follow the last frame */
    CHECK_INT(sw_otl_decide(&x, 3, 232), SW_OTL_REACK);

    /* exact multiple: last frame is a full chunk */
    sw_otl_start(&x, 512, 256);
    sw_otl_advance(&x, 256);
    CHECK_INT(sw_otl_decide(&x, 1, 256), SW_OTL_WRITE);
    /* image smaller than one chunk */
    sw_otl_start(&x, 100, 256);
    CHECK_INT(sw_otl_decide(&x, 0, 100), SW_OTL_WRITE);
    CHECK_INT(sw_otl_decide(&x, 0, 256), SW_OTL_FATAL_SIZE);
    /* seq 0 with expected 0 must not be treated as "expected-1" re-ack */
    CHECK_INT(sw_otl_decide(&x, 0xFFFFFFFFu, 100), SW_OTL_NAK_SEQ);
}
