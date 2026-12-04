/* Session-level tests: the real parser/command/OTA logic driven through a fake HAL. */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "frames.h"
#include "sha256.h"
#include "sw_session.h"
#include "t.h"

#define LOGMAX 16384

typedef struct {
    char     log[LOGMAX];       /* ordered event log: "tx", "drain", "baud:N", ... */
    char     tx[LOGMAX];        /* every transmitted byte */
    size_t   txn;
    uint32_t baud, now;
    bool     pending, commit_ok, confirm_ok, set_id_ok;
    int      write_fail;        /* fail this many ota_write calls */
    uint32_t part_size;
    uint8_t  flash[4096 * 8];
    size_t   flash_n, writes;
    bool     begun, rebooted;
    int      aborts, commits, confirms;
    char     committed_sha[65];
    char     id[17];
    t_sha256_t sha;
    sw_ident_t ident;
} fake_t;

static fake_t F;
static sw_session_t S;

static void ev(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#include <stdarg.h>
static void ev(const char *fmt, ...)
{
    char tmp[128];
    va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);
    size_t l = strlen(F.log);
    snprintf(F.log + l, LOGMAX - l, "%s;", tmp);
}

static void h_tx(void *c, const uint8_t *b, size_t n)
{
    (void)c;
    memcpy(F.tx + F.txn, b, n); F.txn += n; F.tx[F.txn] = 0;
    ev("tx");
}
static void h_drain(void *c) { (void)c; ev("drain"); }
static void h_baud(void *c, uint32_t b) { (void)c; F.baud = b; ev("baud:%u", b); }
static void h_flush(void *c) { (void)c; ev("flush"); }
static uint32_t h_now(void *c) { (void)c; return F.now; }
static void h_ident(void *c, sw_ident_t *o) { (void)c; *o = F.ident; strcpy(o->id, F.id); o->ota_pending = F.pending; }
static bool h_set_id(void *c, const char *id) { (void)c; ev("set_id:%s", id); if (!F.set_id_ok) return false; strcpy(F.id, id); return true; }
static void h_reboot(void *c) { (void)c; ev("reboot"); F.rebooted = true; }
static uint32_t h_part(void *c) { (void)c; return F.part_size; }
static bool h_pending(void *c) { (void)c; return F.pending; }
static bool h_begin(void *c, uint32_t size) { (void)c; ev("begin:%u", size); F.begun = true; F.flash_n = 0; return true; }
static bool h_write(void *c, const uint8_t *d, size_t n)
{
    (void)c;
    if (F.write_fail > 0) { F.write_fail--; return false; }
    memcpy(F.flash + F.flash_n, d, n); F.flash_n += n; F.writes++;
    return true;
}
static void h_abort(void *c) { (void)c; ev("abort"); F.aborts++; F.begun = false; }
static bool h_commit(void *c, const char *hex) { (void)c; ev("commit"); F.commits++; strcpy(F.committed_sha, hex); return F.commit_ok; }
static bool h_confirm(void *c) { (void)c; ev("confirm"); F.confirms++; return F.confirm_ok; }
static void h_sstart(void *c) { (void)c; t_sha256_init(&F.sha); }
static void h_supd(void *c, const uint8_t *d, size_t n) { (void)c; t_sha256_update(&F.sha, d, n); }
static void h_sfin(void *c, char o[65]) { (void)c; t_sha256_hex(&F.sha, o); }

static const sw_hal_t HAL = {
    h_tx, h_drain, h_baud, h_flush, h_now, h_ident, h_set_id, h_reboot,
    h_part, h_pending, h_begin, h_write, h_abort, h_commit, h_confirm, h_sstart, h_supd, h_sfin,
};

static void reset(void)
{
    memset(&F, 0, sizeof F);
    F.baud = 115200; F.part_size = 0x1F0000; F.commit_ok = true; F.confirm_ok = true; F.set_id_ok = true;
    F.now = 100000;
    strcpy(F.ident.fw, "fwtest"); strcpy(F.ident.sha256, "");
    strcpy(F.ident.mac, "AA:BB:CC:00:11:22"); strcpy(F.ident.partition, "ota_0"); strcpy(F.ident.reset, "sw");
    sw_session_init(&S, &HAL, NULL);
}

static void clear_out(void) { F.txn = 0; F.tx[0] = 0; F.log[0] = 0; }
static void put(const void *p, size_t n) { sw_session_feed(&S, p, n); }
static void cmd(const char *json) { put(json, strlen(json)); put("\n", 1); }

/* i-th transmitted line (0 based); "" if none */
static const char *line_n(int i)
{
    static char b[LOGMAX];
    size_t pos = 0;
    for (int k = 0; k <= i; k++) {
        char *nl = memchr(F.tx + pos, '\n', F.txn - pos);
        if (!nl) return "";
        if (k == i) { size_t n = (size_t)(nl - (F.tx + pos)); memcpy(b, F.tx + pos, n); b[n] = 0; return b; }
        pos = (size_t)(nl - F.tx) + 1;
    }
    return "";
}
static int nlines(void) { int n = 0; for (size_t i = 0; i < F.txn; i++) if (F.tx[i] == '\n') n++; return n; }

static uint8_t IMG[1000];
static char IMG_SHA[65];

static void make_image(size_t n)
{
    for (size_t i = 0; i < n; i++) IMG[i] = (uint8_t)((i * 131 + 7) ^ (i >> 3));
    t_sha256_oneshot_hex(IMG, n, IMG_SHA);
}

static void begin(size_t size, int baud, int chunk, const char *sha, const char *extra)
{
    char l[400];
    snprintf(l, sizeof l, "{\"cmd\":\"ota_begin\",\"size\":%zu,\"sha256\":\"%s\",\"baud\":%d,\"chunk\":%d%s}", size, sha, baud, chunk, extra);
    cmd(l);
}

static void frame(uint32_t seq, size_t off, uint16_t len)
{
    uint8_t f[4200];
    size_t n = mk_frame(f, seq, IMG + off, len);
    put(f, n);
}

static void send_all(size_t size, size_t chunk)
{
    uint32_t seq = 0;
    for (size_t off = 0; off < size; off += chunk, seq++) {
        size_t len = size - off < chunk ? size - off : chunk;
        frame(seq, off, (uint16_t)len);
    }
}

static void basic(void)
{
    reset();
    sw_session_send_hello(&S);
    CHECK_STR(line_n(0), "{\"evt\":\"hello\",\"proto\":2,\"caps\":[\"ota\"],\"fw\":\"fwtest\",\"sha256\":\"\",\"id\":\"\",\"mac\":\"AA:BB:CC:00:11:22\","
                         "\"partition\":\"ota_0\",\"ota_pending\":false,\"reset\":\"sw\"}");
    clear_out();

    F.now = 4321;
    cmd("{\"cmd\":\"ping\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"pong\",\"uptime_ms\":4321}");
    cmd("{\"cmd\":\"ping\",\"rid\":77}");
    CHECK_STR(line_n(1), "{\"evt\":\"pong\",\"uptime_ms\":4321,\"rid\":77}");
    cmd("{\"cmd\":\"info\",\"rid\":5}");
    CHECK(strstr(line_n(2), "\"evt\":\"info\"") && strstr(line_n(2), "\"uptime_ms\":4321,\"rid\":5}"));

    clear_out();
    cmd("{\"cmd\":\"set_id\",\"id\":\"DRONE_1\",\"rid\":8}");
    CHECK_STR(line_n(0), "{\"evt\":\"id\",\"id\":\"DRONE_1\",\"rid\":8}");
    CHECK_STR(F.log, "set_id:DRONE_1;tx;");                 /* persisted BEFORE the reply */
    CHECK_STR(F.id, "DRONE_1");
    clear_out();
    cmd("{\"cmd\":\"info\"}");
    CHECK(strstr(line_n(0), "\"id\":\"DRONE_1\""));

    clear_out();
    cmd("{\"cmd\":\"set_id\",\"id\":\"bad id\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"error\",\"reason\":\"bad_arg\",\"cmd\":\"set_id\",\"field\":\"id\"}");
    CHECK_STR(F.id, "DRONE_1");                             /* untouched */
    clear_out();
    F.set_id_ok = false;
    cmd("{\"cmd\":\"set_id\",\"id\":\"X\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"error\",\"reason\":\"storage\",\"cmd\":\"set_id\"}");
    F.set_id_ok = true;

    clear_out();
    cmd("{\"cmd\":\"reboot\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"rebooting\"}");
    CHECK_STR(F.log, "tx;drain;reboot;");                   /* reply, drain TX, then restart */
}

/* contract 3, 11: `caps` lists "mesh" only when the mesh really runs; the Pi treats a firmware without it as degraded */
static int mk_cmds;
static bool mk_up;
static bool mk_cmd(void *c, const sw_cmd_t *cmd) { (void)c; (void)cmd; mk_cmds++; return true; }
static void mk_pause(void *c, bool p) { (void)c; (void)p; }
static bool mk_upf(void *c) { (void)c; return mk_up; }
static const sw_mesh_link_t MLINK = {mk_cmd, mk_pause, mk_upf};
static const sw_mesh_link_t MLINK_NOUP = {mk_cmd, mk_pause, NULL};

#define CAPS_MESH "\"caps\":[\"ota\",\"mesh\"],"
#define CAPS_OTA  "\"caps\":[\"ota\"],"

static void caps_tests(void)
{
    /* mesh up: hello and info say it, mesh commands go to the mesh */
    reset();
    sw_session_set_mesh(&S, &MLINK, NULL);
    mk_up = true; mk_cmds = 0;
    sw_session_send_hello(&S);
    CHECK(strstr(line_n(0), "\"proto\":2," CAPS_MESH "\"fw\"") != NULL);
    cmd("{\"cmd\":\"info\",\"rid\":1}");
    CHECK(strstr(line_n(1), "\"proto\":2," CAPS_MESH "\"fw\"") != NULL);
    cmd("{\"cmd\":\"peers\",\"rid\":2}");
    CHECK_INT(mk_cmds, 1);
    CHECK_STR(line_n(2), "");                                    /* the reply, if any, comes from the mesh side */

    /* the radio bring-up failed: ["ota"] in hello and info, and every mesh command answers busy without reaching the mesh */
    reset();
    sw_session_set_mesh(&S, &MLINK, NULL);
    mk_up = false; mk_cmds = 0;
    sw_session_send_hello(&S);
    CHECK(strstr(line_n(0), "\"proto\":2," CAPS_OTA "\"fw\"") != NULL);
    cmd("{\"cmd\":\"info\",\"rid\":1}");
    CHECK(strstr(line_n(1), "\"proto\":2," CAPS_OTA "\"fw\"") != NULL);
    static const char *const MESH_CMDS[] = {
        "{\"cmd\":\"peers\",\"rid\":3}", "{\"cmd\":\"status\",\"rid\":3}", "{\"cmd\":\"mesh_config\",\"rid\":3}",
        "{\"cmd\":\"send\",\"to\":\"*\",\"data\":{},\"rid\":3}", "{\"cmd\":\"set_state\",\"data\":{},\"rid\":3}"};
    static const char *const NAMES[] = {"peers", "status", "mesh_config", "send", "set_state"};
    for (unsigned i = 0; i < sizeof MESH_CMDS / sizeof MESH_CMDS[0]; i++) {
        clear_out();
        cmd(MESH_CMDS[i]);
        char want[96];
        snprintf(want, sizeof want, "{\"evt\":\"error\",\"reason\":\"busy\",\"cmd\":\"%s\",\"rid\":3}", NAMES[i]);
        CHECK_STR(line_n(0), want);
    }
    CHECK_INT(mk_cmds, 0);
    clear_out();
    cmd("{\"cmd\":\"ping\",\"rid\":4}");                      /* v1 commands are unaffected */
    CHECK(strstr(line_n(0), "\"evt\":\"pong\"") != NULL);

    /* `info` reports the live state: a radio that came up after hello (hello waited its bound and said ["ota"]) */
    mk_up = true;
    clear_out();
    cmd("{\"cmd\":\"info\",\"rid\":5}");
    CHECK(strstr(line_n(0), CAPS_MESH) != NULL);

    /* a link without the optional `up` hook is a mesh that is there; no link at all is no mesh (the test-only image) */
    reset();
    sw_session_set_mesh(&S, &MLINK_NOUP, NULL);
    sw_session_send_hello(&S);
    CHECK(strstr(line_n(0), CAPS_MESH) != NULL);
    reset();
    sw_session_send_hello(&S);
    CHECK(strstr(line_n(0), CAPS_OTA) != NULL);
}

static void errors(void)
{
    reset();
    cmd("not json at all");
    CHECK_STR(line_n(0), "{\"evt\":\"error\",\"reason\":\"bad_json\"}");
    cmd("{\"cmd\":\"fly\",\"rid\":3}");
    CHECK_STR(line_n(1), "{\"evt\":\"error\",\"reason\":\"unknown_cmd\",\"cmd\":\"fly\",\"rid\":3}");
    cmd("{\"cmd\":7}");
    CHECK_STR(line_n(2), "{\"evt\":\"error\",\"reason\":\"bad_arg\",\"field\":\"cmd\"}");
    cmd("[]");
    CHECK_STR(line_n(3), "{\"evt\":\"error\",\"reason\":\"bad_json\"}");
    cmd("{\"cmd\":\"ping\",\"rid\":\"x\"}");
    CHECK_STR(line_n(4), "{\"evt\":\"error\",\"reason\":\"bad_arg\",\"cmd\":\"ping\",\"field\":\"rid\"}");
    CHECK_INT(nlines(), 5);
    CHECK(!F.rebooted);

    clear_out();
    cmd("");                                                /* blank / whitespace lines are ignored */
    cmd("   ");
    put("\r\n", 2);
    CHECK_INT(nlines(), 0);
    put("{\"cmd\":\"ping\"}\r\n", 16);                       /* CRLF accepted */
    CHECK_INT(nlines(), 1);

    clear_out();                                            /* overlong line: exactly one bad_line */
    char big[800]; memset(big, 'z', sizeof big);
    put(big, 700); put(big, 100); put("\n", 1);
    CHECK_INT(nlines(), 1);
    CHECK_STR(line_n(0), "{\"evt\":\"error\",\"reason\":\"bad_line\"}");
    cmd("{\"cmd\":\"ping\"}");
    CHECK_INT(nlines(), 2);
    CHECK(strstr(line_n(1), "pong"));
}

static void confirm_tests(void)
{
    reset();
    cmd("{\"cmd\":\"ota_confirm\"}");                       /* nothing pending */
    CHECK_STR(line_n(0), "{\"evt\":\"ota_confirmed\"}");
    CHECK_INT(F.confirms, 0);

    clear_out(); F.pending = true;
    cmd("{\"cmd\":\"ota_confirm\",\"rid\":2}");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_confirmed\",\"rid\":2}");
    CHECK_INT(F.confirms, 1);

    clear_out(); F.confirm_ok = false;
    cmd("{\"cmd\":\"ota_confirm\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"write\"}");

    /* ota_begin while the running image is still pending: ota_error begin, nothing started */
    clear_out(); make_image(1000);
    begin(1000, 115200, 256, IMG_SHA, "");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"begin\"}");
    CHECK(!F.begun); CHECK(!sw_session_ota_active(&S));
}

static void ota_good(int req_baud, uint32_t want_baud, int chunk)
{
    reset(); make_image(1000);
    clear_out();
    begin(1000, req_baud, chunk, IMG_SHA, ",\"rid\":11");
    char want[120];
    snprintf(want, sizeof want, "{\"evt\":\"ota_ready\",\"baud\":%u,\"chunk\":%d,\"rid\":11}", want_baud, chunk);
    CHECK_STR(line_n(0), want);
    if (want_baud != 115200) {
        char wl[160];
        snprintf(wl, sizeof wl, "begin:1000;tx;drain;baud:%u;flush;", want_baud);   /* reply @old baud, drain, THEN switch */
        CHECK_STR(F.log, wl);
    } else {
        CHECK_STR(F.log, "begin:1000;tx;drain;");
    }
    CHECK_INT(sw_session_baud(&S), want_baud);
    CHECK(sw_session_ota_active(&S));

    clear_out();
    send_all(1000, (size_t)chunk);
    int frames = (1000 + chunk - 1) / chunk;
    CHECK_INT(nlines(), frames);
    for (int i = 0; i < frames; i++) {
        char w[64]; snprintf(w, sizeof w, "{\"evt\":\"ota_ack\",\"seq\":%d}", i);
        CHECK_STR(line_n(i), w);
    }
    CHECK_INT(F.flash_n, 1000);
    CHECK(memcmp(F.flash, IMG, 1000) == 0);

    clear_out();
    cmd("{\"cmd\":\"ota_end\",\"rid\":12}");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_ok\",\"rid\":12}");
    CHECK_STR(F.log, "commit;tx;drain;reboot;");
    CHECK_STR(F.committed_sha, IMG_SHA);
    CHECK(F.rebooted); CHECK_INT(F.aborts, 0);
}

static void expect_back_to_normal(const char *what)
{
    (void)what;
    CHECK(!sw_session_ota_active(&S));
    CHECK_INT(sw_session_baud(&S), 115200);
    CHECK_INT(F.baud, 115200);
    clear_out();
    cmd("{\"cmd\":\"ping\"}");
    CHECK(strstr(line_n(0), "\"evt\":\"pong\""));
}

static void ota_faults(void)
{
    /* wrong sha: rejected, old firmware keeps running, back at 115200, esp_ota_abort called, never committed */
    reset(); make_image(1000);
    char wrong[65]; strcpy(wrong, IMG_SHA); wrong[0] = wrong[0] == '0' ? '1' : '0';
    begin(1000, 460800, 256, wrong, "");
    clear_out();
    send_all(1000, 256);
    clear_out();
    cmd("{\"cmd\":\"ota_end\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"sha256\"}");
    CHECK_STR(F.log, "abort;tx;drain;baud:115200;");
    CHECK_INT(F.commits, 0); CHECK(!F.rebooted); CHECK_INT(F.aborts, 1);
    expect_back_to_normal("sha");

    /* size mismatch at ota_end (frames missing) */
    reset(); make_image(1000);
    begin(1000, 230400, 256, IMG_SHA, "");
    frame(0, 0, 256); frame(1, 256, 256);
    clear_out();
    cmd("{\"cmd\":\"ota_end\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"size\"}");
    CHECK_INT(F.aborts, 1); CHECK_INT(F.commits, 0);
    expect_back_to_normal("size");

    /* bad CRC then a good retry; the NAK carries only seq and reason */
    reset(); make_image(1000);
    begin(1000, 115200, 256, IMG_SHA, "");
    clear_out();
    uint8_t f[300]; size_t n = mk_frame(f, 0, IMG, 256);
    f[n - 2] ^= 0x10;
    put(f, n);
    CHECK_STR(line_n(0), "{\"evt\":\"ota_nak\",\"seq\":0,\"reason\":\"crc\"}");
    CHECK_INT(F.flash_n, 0);
    frame(0, 0, 256);
    CHECK_STR(line_n(1), "{\"evt\":\"ota_ack\",\"seq\":0}");
    CHECK_INT(F.flash_n, 256);

    /* duplicate seq (the Pi missed our ACK): ACK again, no second write */
    size_t w = F.writes;
    frame(0, 0, 256);
    CHECK_STR(line_n(2), "{\"evt\":\"ota_ack\",\"seq\":0}");
    CHECK_INT(F.writes, w); CHECK_INT(F.flash_n, 256);
    frame(1, 256, 256);
    frame(1, 256, 256);                                      /* and again for the newer one */
    CHECK_STR(line_n(4), "{\"evt\":\"ota_ack\",\"seq\":1}");
    CHECK_INT(F.flash_n, 512);

    /* skipped seq / far-behind seq: NAK with expect */
    clear_out();
    frame(3, 768, 232);
    CHECK_STR(line_n(0), "{\"evt\":\"ota_nak\",\"seq\":3,\"reason\":\"seq\",\"expect\":2}");
    frame(0, 0, 256);
    CHECK_STR(line_n(1), "{\"evt\":\"ota_nak\",\"seq\":0,\"reason\":\"seq\",\"expect\":2}");
    CHECK_INT(F.flash_n, 512);
    frame(2, 512, 256); frame(3, 768, 232);
    clear_out();
    cmd("{\"cmd\":\"ota_end\"}");                             /* the image is intact after all that */
    CHECK_STR(line_n(0), "{\"evt\":\"ota_ok\"}");
    CHECK(memcmp(F.flash, IMG, 1000) == 0);

    /* frame beyond the announced size: fatal ota_error size, aborted */
    reset(); make_image(1000);
    begin(300, 115200, 256, IMG_SHA, "");
    frame(0, 0, 256);
    clear_out();
    frame(1, 256, 256);                                      /* 44 bytes remain, 256 sent */
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"size\"}");
    CHECK_INT(F.aborts, 1);
    expect_back_to_normal("overrun");

    /* a flash write error NAKs "write" and a retry can still succeed */
    reset(); make_image(1000);
    begin(1000, 115200, 256, IMG_SHA, "");
    clear_out();
    F.write_fail = 1;
    frame(0, 0, 256);
    CHECK_STR(line_n(0), "{\"evt\":\"ota_nak\",\"seq\":0,\"reason\":\"write\"}");
    frame(0, 0, 256);
    CHECK_STR(line_n(1), "{\"evt\":\"ota_ack\",\"seq\":0}");

    /* commit failure (NVS / set_boot_partition): ota_error write, no reboot, back to 115200 */
    reset(); make_image(1000);
    begin(1000, 460800, 256, IMG_SHA, "");
    send_all(1000, 256);
    clear_out();
    F.commit_ok = false;
    cmd("{\"cmd\":\"ota_end\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"write\"}");
    CHECK(!F.rebooted);
    expect_back_to_normal("commit");

    /* ota_end / ota_abort with nothing running */
    reset();
    cmd("{\"cmd\":\"ota_end\"}");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"begin\"}");
    cmd("{\"cmd\":\"ota_abort\"}");
    CHECK_STR(line_n(1), "{\"evt\":\"ota_aborted\"}");
    CHECK_INT(F.aborts, 0);
}

static void ota_begin_errors(void)
{
    reset(); make_image(1000);
    begin(F.part_size + 1, 115200, 256, IMG_SHA, ",\"rid\":4");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"size\",\"rid\":4}");
    begin(0, 115200, 256, IMG_SHA, "");
    CHECK_STR(line_n(1), "{\"evt\":\"ota_error\",\"reason\":\"size\"}");
    begin(1000, 57600, 256, IMG_SHA, "");
    CHECK_STR(line_n(2), "{\"evt\":\"ota_error\",\"reason\":\"baud\"}");
    cmd("{\"cmd\":\"ota_begin\",\"size\":\"1000\",\"sha256\":\"00\",\"baud\":115200,\"chunk\":256}");
    CHECK_STR(line_n(3), "{\"evt\":\"error\",\"reason\":\"bad_arg\",\"cmd\":\"ota_begin\",\"field\":\"size\"}");
    CHECK(!F.begun); CHECK_STR(F.log, "tx;tx;tx;tx;");

    /* busy: the running transfer is not disturbed */
    clear_out();
    begin(1000, 115200, 256, IMG_SHA, "");
    frame(0, 0, 256);
    begin(1000, 115200, 256, IMG_SHA, "");
    CHECK_STR(line_n(2), "{\"evt\":\"ota_error\",\"reason\":\"busy\"}");
    CHECK(sw_session_ota_active(&S)); CHECK_INT(F.aborts, 0);
    frame(1, 256, 256);
    CHECK_STR(line_n(3), "{\"evt\":\"ota_ack\",\"seq\":1}");

    /* chunk the device accepts: C' = C (never raised) */
    reset(); make_image(1000);
    begin(1000, 500000, 4096, IMG_SHA, "");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_ready\",\"baud\":460800,\"chunk\":4096}");
}

static void ota_abort_timeout_reboot(void)
{
    reset(); make_image(1000);
    begin(1000, 921600, 256, IMG_SHA, "");
    frame(0, 0, 256);
    clear_out();
    cmd("{\"cmd\":\"ota_abort\",\"rid\":6}");
    CHECK_STR(line_n(0), "{\"evt\":\"ota_aborted\",\"rid\":6}");
    CHECK_STR(F.log, "abort;tx;drain;baud:115200;");
    expect_back_to_normal("abort");

    /* 10 s of silence: abort, drop to 115200, THEN ota_error timeout (contract 5.5) */
    reset(); make_image(1000);
    begin(1000, 460800, 256, IMG_SHA, "");
    frame(0, 0, 256);
    clear_out();
    F.now += 9999; sw_session_tick(&S);
    CHECK(sw_session_ota_active(&S)); CHECK_INT(nlines(), 0);
    F.now += 2; sw_session_tick(&S);                         /* 10001 ms since the last byte */
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"timeout\"}");
    CHECK_STR(F.log, "abort;drain;baud:115200;tx;drain;");   /* the error leaves AFTER the baud change */
    expect_back_to_normal("timeout");

    /* ... also when the transfer runs at 115200 already (no baud change at all) */
    reset(); make_image(1000);
    begin(1000, 115200, 256, IMG_SHA, "");
    frame(0, 0, 256);
    clear_out();
    F.now += 10001; sw_session_tick(&S);
    CHECK_STR(line_n(0), "{\"evt\":\"ota_error\",\"reason\":\"timeout\"}");
    CHECK_STR(F.log, "abort;drain;tx;drain;");
    expect_back_to_normal("timeout115200");

    /* any byte restarts the 10 s silence window */
    reset(); make_image(1000);
    begin(1000, 460800, 256, IMG_SHA, "");
    F.now += 9000; frame(0, 0, 256);
    F.now += 9000; sw_session_tick(&S);
    CHECK(sw_session_ota_active(&S));

    /* reboot during OTA aborts first */
    reset(); make_image(1000);
    begin(1000, 460800, 256, IMG_SHA, "");
    frame(0, 0, 256);
    clear_out();
    cmd("{\"cmd\":\"reboot\"}");
    CHECK_STR(F.log, "abort;tx;drain;reboot;");
    CHECK_STR(line_n(0), "{\"evt\":\"rebooting\"}");
    CHECK_INT(F.commits, 0);

    /* noise and half lines in OTA mode do not produce error floods */
    reset(); make_image(1000);
    begin(1000, 115200, 256, IMG_SHA, "");
    clear_out();
    srand(3);
    uint8_t noise[2000];
    for (size_t i = 0; i < sizeof noise; i++) { do noise[i] = (uint8_t)rand(); while (noise[i] == 0xA5 || noise[i] == '\n'); }
    put(noise, sizeof noise);
    CHECK_INT(nlines(), 0);
    frame(0, 0, 256);                                        /* and the next frame is fine */
    CHECK_STR(line_n(0), "{\"evt\":\"ota_ack\",\"seq\":0}");
}

/* Random streams through the whole session (both modes): no crash / sanitizer report, and every byte the device
 * transmits is one well-formed `{"evt":...}` line of at most 512 bytes. */
static void fuzz_session(void)
{
    static const char *cmds[] = {
        "{\"cmd\":\"ping\"}", "{\"cmd\":\"info\",\"rid\":5}", "{\"cmd\":\"set_id\",\"id\":\"X_1\"}",
        "{\"cmd\":\"ota_end\"}", "{\"cmd\":\"ota_abort\"}", "{\"cmd\":\"ota_confirm\"}", "{\"cmd\":\"nope\"}",
        "{\"cmd\":\"ota_begin\",\"size\":700,\"sha256\":\"%s\",\"baud\":460800,\"chunk\":256}", "{", "[]", "{\"cmd\":5}",
    };
    srand(12345);
    make_image(1000);
    int lines_seen = 0;
    for (int round = 0; round < 400; round++) {
        reset();
        for (int step = 0; step < 60; step++) {
            uint8_t chunk[600];
            size_t n = 0;
            switch (rand() % 6) {
            case 0: {                                           /* a command line */
                char l[400];
                snprintf(l, sizeof l, cmds[rand() % (sizeof cmds / sizeof cmds[0])], IMG_SHA);
                n = (size_t)snprintf((char *)chunk, sizeof chunk, "%s\n", l);
                break;
            }
            case 1: {                                           /* a (possibly wrong) frame */
                uint32_t seq = (uint32_t)(rand() % 6);
                uint16_t len = (uint16_t)(1 + rand() % 256);
                n = mk_frame(chunk, seq, IMG, len);
                if (rand() % 4 == 0) chunk[rand() % n] ^= (uint8_t)(1 + rand() % 255);
                break;
            }
            case 2: n = (size_t)(1 + rand() % 500); for (size_t i = 0; i < n; i++) chunk[i] = (uint8_t)rand(); break;
            case 3: n = (size_t)(1 + rand() % 500); for (size_t i = 0; i < n; i++) chunk[i] = (uint8_t)(0x20 + rand() % 95); break;
            case 4: chunk[0] = 0xA5; n = 1 + (size_t)(rand() % 12); for (size_t i = 1; i < n; i++) chunk[i] = (uint8_t)rand(); break;
            default: chunk[0] = '\n'; n = 1; F.now += (uint32_t)(rand() % 400); sw_session_tick(&S); break;
            }
            if (rand() % 3 == 0) {                              /* split the chunk */
                size_t cut = n ? (size_t)rand() % n : 0;
                put(chunk, cut); F.now += (uint32_t)(rand() % 300); put(chunk + cut, n - cut);
            } else {
                put(chunk, n);
            }
            if (rand() % 50 == 0) { F.now += 11000; sw_session_tick(&S); }
            F.rebooted = false;
            if (F.txn) {
                size_t pos = 0;
                while (pos < F.txn) {
                    char *nl = memchr(F.tx + pos, '\n', F.txn - pos);
                    CHECK(nl != NULL);
                    if (!nl) break;
                    size_t ll = (size_t)(nl - (F.tx + pos)) + 1;
                    CHECK(ll <= 512);
                    sw_mj_doc_t d;
                    CHECK_INT(sw_mj_parse(&d, F.tx + pos, ll - 1), SW_MJ_OK);
                    CHECK(sw_mj_find(&d, "evt") != NULL);
                    pos += ll;
                    lines_seen++;
                }
                clear_out();
            }
            F.log[0] = 0;
            if (F.commits || F.aborts > 1000) { F.commits = 0; }
        }
    }
    CHECK(lines_seen > 1000);
}

void test_session(void)
{
    basic();
    caps_tests();
    errors();
    confirm_tests();
    ota_good(460800, 460800, 1024);
    ota_good(921600, 921600, 256);
    ota_good(115200, 115200, 512);
    ota_good(230400, 230400, 4096);
    ota_good(500000, 460800, 256);                           /* B' = greatest allowed <= B */
    ota_faults();
    ota_begin_errors();
    ota_abort_timeout_reboot();
    fuzz_session();
}
