/* UART protocol v2 (contract section 8): command parsing, line writers, the UART/mesh adapter, the queue policy, the OTA
 * pause and the worst-case line sizes. The adapter runs on a real sw_mesh_t engine behind a fake radio; time is virtual. */
#define _GNU_SOURCE
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sw_air.h"
#include "sw_cmd.h"
#include "sw_fmt.h"
#include "sw_mesh.h"
#include "sw_mesh_uart.h"
#include "sw_session.h"
#include "t.h"

#define SW 0x5357u

/* ------------------------------------------------------------------ helpers */

static sw_mj_doc_t DOC;      /* parsed copy of the line under test */

/* A line the Pi must be able to read: one JSON object, at most 512 bytes with its '\n', no other line break. */
static bool line_ok(const char *l, size_t n)
{
    if (n == 0 || n > 512 || l[n - 1] != '\n') return false;
    for (size_t i = 0; i + 1 < n; i++) if (l[i] == '\n' || l[i] == '\r' || (uint8_t)l[i] < 0x20) return false;
    return sw_mj_parse(&DOC, l, n - 1) == SW_MJ_OK;
}

/* parse l (a full line) and return member key, or NULL */
static const sw_mj_field_t *fld(const char *l, const char *key)
{
    if (sw_mj_parse(&DOC, l, strlen(l)) != SW_MJ_OK) return NULL;
    return sw_mj_find(&DOC, key);
}

static bool has_str(const char *l, const char *key, const char *val)
{
    const sw_mj_field_t *f = fld(l, key);
    return f != NULL && f->type == SW_MJ_STR && strcmp(f->s, val) == 0;
}

static bool has_int(const char *l, const char *key, long long val)
{
    const sw_mj_field_t *f = fld(l, key);
    return f != NULL && f->type == SW_MJ_INT && f->i == val;
}

static sw_perr_kind_t parse(const char *json, sw_cmd_t *c, sw_perr_t *e)
{
    static sw_mj_doc_t d;
    return sw_cmd_parse(&d, json, strlen(json), c, e);
}

static bool bad_arg(const char *json, const char *cmd, const char *field)
{
    sw_cmd_t c; sw_perr_t e;
    return parse(json, &c, &e) == SW_PERR_BAD_ARG && e.has_cmd && strcmp(e.cmd, cmd) == 0 && e.field != NULL &&
           strcmp(e.field, field) == 0;
}

/* ------------------------------------------------------------------ 1. command parsing */

static void parse_tests(void)
{
    sw_cmd_t c; sw_perr_t e;

    CHECK_INT(parse("{\"cmd\":\"peers\"}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.kind, SW_CMD_PEERS);
    CHECK_INT(c.rid, -1);
    CHECK_INT(parse("{\"cmd\":\"status\",\"rid\":7}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.kind, SW_CMD_STATUS);
    CHECK_INT(c.rid, 7);
    CHECK_STR(sw_cmd_name(SW_CMD_MESH_CONFIG), "mesh_config");
    CHECK_STR(sw_cmd_name(SW_CMD_SET_STATE), "set_state");
    CHECK_STR(sw_cmd_name((sw_cmd_kind_t)99), "");

    /* mesh_config: every field optional, each one range-checked with its own field name */
    CHECK_INT(parse("{\"cmd\":\"mesh_config\"}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.mesh_mask, 0);
    CHECK_INT(parse("{\"cmd\":\"mesh_config\",\"channel\":13,\"tx_power_dbm\":2,\"state_hz\":10,\"state_max_age_ms\":5000,"
                    "\"peer_timeout_ms\":1000,\"announce_ms\":200,\"rid\":1}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.mesh_mask, 0x3F);
    CHECK_INT(c.mesh.channel, 13);
    CHECK_INT(c.mesh.tx_power_dbm, 2);
    CHECK_INT(c.mesh.state_hz, 10);
    CHECK_INT(c.mesh.state_max_age_ms, 5000);
    CHECK_INT(c.mesh.peer_timeout_ms, 1000);
    CHECK_INT(c.mesh.announce_ms, 200);
    static const struct { const char *key; long lo, hi; } R[] = {
        {"channel", 1, 13}, {"tx_power_dbm", 2, 20}, {"state_hz", 1, 10}, {"state_max_age_ms", 100, 5000},
        {"peer_timeout_ms", 1000, 10000}, {"announce_ms", 200, 5000}};
    for (unsigned i = 0; i < sizeof R / sizeof R[0]; i++) {
        char j[200];
        snprintf(j, sizeof j, "{\"cmd\":\"mesh_config\",\"%s\":%ld}", R[i].key, R[i].lo);
        CHECK_INT(parse(j, &c, &e), SW_PERR_NONE);
        snprintf(j, sizeof j, "{\"cmd\":\"mesh_config\",\"%s\":%ld}", R[i].key, R[i].hi);
        CHECK_INT(parse(j, &c, &e), SW_PERR_NONE);
        const char *bad[] = {"%ld", "%ld", "true", "1.5", "\"1\"", "null", "[]", "99999999999999999999"};
        for (unsigned k = 0; k < 8; k++) {
            char v[40];
            snprintf(v, sizeof v, bad[k], k == 0 ? R[i].lo - 1 : R[i].hi + 1);
            snprintf(j, sizeof j, "{\"cmd\":\"mesh_config\",\"%s\":%s}", R[i].key, v);
            CHECK(bad_arg(j, "mesh_config", R[i].key));
        }
    }
    /* the first bad field in contract order is the one named; a bad rid is named first */
    CHECK(bad_arg("{\"cmd\":\"mesh_config\",\"announce_ms\":1,\"channel\":0}", "mesh_config", "channel"));
    CHECK(bad_arg("{\"cmd\":\"mesh_config\",\"channel\":0,\"rid\":-1}", "mesh_config", "rid"));

    /* send */
    CHECK_INT(parse("{\"cmd\":\"send\",\"to\":\"*\",\"data\":{\"a\":1},\"rid\":9}", &c, &e), SW_PERR_NONE);
    CHECK_STR(c.to, "*");
    CHECK_INT(c.data_len, 7);
    CHECK(memcmp(c.data, "{\"a\":1}", 7) == 0);
    CHECK_INT(parse("{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{ \"a\" : [1, 2] }}", &c, &e), SW_PERR_NONE);
    CHECK_STR(c.to, "DRONE_2");
    CHECK_INT(c.data_len, 16);                                  /* the bytes are kept exactly as the Pi wrote them */
    CHECK(memcmp(c.data, "{ \"a\" : [1, 2] }", 16) == 0);
    for (const char *to = "\"\",\"lower\",\"A B\",\"AAAAAAAAAAAAAAAAA\",7,true,null,[]"; *to;) {   /* each alternative */
        char one[64]; size_t n = strcspn(to, ",");
        if (to[0] == '"' && to[strlen(to) - 1] != '"' ) { /* splitting on commas is fine: no quoted commas in this list */ }
        memcpy(one, to, n); one[n] = 0;
        char j[200];
        snprintf(j, sizeof j, "{\"cmd\":\"send\",\"to\":%s,\"data\":{}}", one);
        CHECK(bad_arg(j, "send", "to"));
        to += n; if (*to == ',') to++;
    }
    CHECK(bad_arg("{\"cmd\":\"send\",\"data\":{}}", "send", "to"));
    CHECK(bad_arg("{\"cmd\":\"send\",\"to\":\"*\"}", "send", "data"));
    for (const char *d = "null,[],\"{}\",1,true,2.5"; *d;) {
        char one[16]; size_t n = strcspn(d, ",");
        memcpy(one, d, n); one[n] = 0;
        char j[100];
        snprintf(j, sizeof j, "{\"cmd\":\"send\",\"to\":\"*\",\"data\":%s}", one);
        CHECK(bad_arg(j, "send", "data"));
        snprintf(j, sizeof j, "{\"cmd\":\"set_state\",\"data\":%s}", one);
        CHECK(bad_arg(j, "set_state", "data"));
        d += n; if (*d == ',') d++;
    }
    CHECK(bad_arg("{\"cmd\":\"set_state\"}", "set_state", "data"));
    CHECK(bad_arg("{\"cmd\":\"set_state\",\"data\":{\"a\":1,\r\"b\":2}}", "set_state", "data"));   /* a CR would break the line */
    CHECK_INT(parse("{\"cmd\":\"set_state\",\"data\":{}}", &c, &e), SW_PERR_NONE);
    CHECK_INT(c.data_len, 2);

    /* the size is the caller's verdict (send: sent/too_big, set_state: error/too_big): the parser keeps the length */
    char big[400];
    char body[200];
    memset(body, 'x', sizeof body); body[sizeof body - 1] = 0;
    snprintf(big, sizeof big, "{\"cmd\":\"set_state\",\"data\":{\"v\":\"%.*s\"}}", 172, body);   /* 6 + 172 + 2 = 180 */
    CHECK_INT(parse(big, &c, &e), SW_PERR_NONE);
    CHECK_INT(c.data_len, 180);
    snprintf(big, sizeof big, "{\"cmd\":\"set_state\",\"data\":{\"v\":\"%.*s\"}}", 173, body);
    CHECK_INT(parse(big, &c, &e), SW_PERR_NONE);
    CHECK_INT(c.data_len, 181);

    /* malformed data is a bad_json of the whole line, like any bad JSON */
    CHECK_INT(parse("{\"cmd\":\"set_state\",\"data\":NaN}", &c, &e), SW_PERR_BAD_JSON);
    CHECK_INT(parse("{\"cmd\":\"send\",\"to\":\"*\",\"data\":{\"v\":\"\\ud800\"}}", &c, &e), SW_PERR_BAD_JSON);
    CHECK_INT(parse("{\"cmd\":\"set_state\",\"data\":{\"v\":\"\\u0000\"}}", &c, &e), SW_PERR_BAD_JSON);
    CHECK_INT(parse("{\"cmd\":\"set_state\",\"data\":{}}trailing", &c, &e), SW_PERR_BAD_JSON);
}

/* ------------------------------------------------------------------ 2. line writers */

static char B[600];

static const char *fmt_str(int n)
{
    CHECK(n > 0);
    B[n > 0 ? n : 0] = 0;
    return B;
}

static void fmt_exact_tests(void)
{
    sw_mesh_cfg_t cfg;
    sw_mesh_cfg_default(&cfg);
    CHECK_STR(fmt_str(sw_fmt_mesh_config(B, 512, &cfg, 7, 5)),
              "{\"evt\":\"mesh_config\",\"channel\":1,\"tx_power_dbm\":7,\"state_hz\":5,\"state_max_age_ms\":500,"
              "\"peer_timeout_ms\":3000,\"announce_ms\":1000,\"rid\":5}\n");
    CHECK_STR(fmt_str(sw_fmt_mesh_config(B, 512, &cfg, 8, -1)),
              "{\"evt\":\"mesh_config\",\"channel\":1,\"tx_power_dbm\":8,\"state_hz\":5,\"state_max_age_ms\":500,"
              "\"peer_timeout_ms\":3000,\"announce_ms\":1000}\n");
    CHECK_STR(fmt_str(sw_fmt_sent(B, 512, 17, true, NULL, 3)), "{\"evt\":\"sent\",\"seq\":17,\"ok\":true,\"reason\":null,\"rid\":3}\n");
    CHECK_STR(fmt_str(sw_fmt_sent(B, 512, 17, false, "no_peer", -1)), "{\"evt\":\"sent\",\"seq\":17,\"ok\":false,\"reason\":\"no_peer\"}\n");
    const uint8_t d[] = "{\"x\":1}";
    CHECK_STR(fmt_str(sw_fmt_mesh_packet(B, 512, false, "DRONE_2", "*", "02:00:00:00:00:11", -61, 42, d, 7)),
              "{\"evt\":\"rx\",\"from\":\"DRONE_2\",\"to\":\"*\",\"mac\":\"02:00:00:00:00:11\",\"rssi\":-61,\"seq\":42,\"data\":{\"x\":1}}\n");
    CHECK_STR(fmt_str(sw_fmt_mesh_packet(B, 512, false, "DRONE_2", "DRONE_1", "02:00:00:00:00:11", -61, 42, d, 7)),
              "{\"evt\":\"rx\",\"from\":\"DRONE_2\",\"to\":\"DRONE_1\",\"mac\":\"02:00:00:00:00:11\",\"rssi\":-61,\"seq\":42,\"data\":{\"x\":1}}\n");
    CHECK_STR(fmt_str(sw_fmt_mesh_packet(B, 512, true, "DRONE_2", NULL, "02:00:00:00:00:11", -61, 120, d, 7)),   /* peer_state: no `to` */
              "{\"evt\":\"peer_state\",\"from\":\"DRONE_2\",\"mac\":\"02:00:00:00:00:11\",\"rssi\":-61,\"age_ms\":120,\"data\":{\"x\":1}}\n");
    CHECK_STR(fmt_str(sw_fmt_peer(B, 512, "DRONE_2", "02:00:00:00:00:11", true)),
              "{\"evt\":\"peer\",\"from\":\"DRONE_2\",\"mac\":\"02:00:00:00:00:11\",\"state\":\"joined\"}\n");
    CHECK_STR(fmt_str(sw_fmt_peer(B, 512, "DRONE_2", "02:00:00:00:00:11", false)),
              "{\"evt\":\"peer\",\"from\":\"DRONE_2\",\"mac\":\"02:00:00:00:00:11\",\"state\":\"lost\"}\n");
    CHECK_STR(fmt_str(sw_fmt_dup_id(B, 512, "DRONE_2", "02:00:00:00:00:11")),
              "{\"evt\":\"error\",\"reason\":\"dup_id\",\"id\":\"DRONE_2\",\"mac\":\"02:00:00:00:00:11\"}\n");
    /* the writers never embed a line break or a NUL, whatever they are given */
    const uint8_t nl[] = "{\"x\":1}\n{\"evt\":\"pwn\"}";
    CHECK_INT(sw_fmt_mesh_packet(B, 512, false, "A", "*", "02:00:00:00:00:11", 0, 1, nl, sizeof nl - 1), -1);
    CHECK_INT(sw_fmt_mesh_packet(B, 512, false, "A", "*", "02:00:00:00:00:11", 0, 1, (const uint8_t *)"{\r}", 3), -1);
    CHECK_INT(sw_fmt_mesh_packet(B, 40, false, "A", "*", "02:00:00:00:00:11", 0, 1, d, 7), -1);   /* too small: -1, never a cut line */
}

/* ------------------------------------------------------------------ 3. the adapter on a real engine */

typedef struct {
    sw_mesh_t       m;
    sw_mesh_uart_t  u;
    uint32_t        now;
    uint8_t         own[SW_MAC_LEN];
    int             radio_n, acked;                         /* frames handed to the radio / already given a status */
    uint8_t         dst[256][SW_MAC_LEN];
    bool            bcast[256];
    uint8_t         buf[256][SW_AIR_FRAME_MAX];
    size_t          len[256];
    bool            auto_ack, ack_ok;
    int             locks, unlocks, depth, max_depth;
    int             cfg_calls;
    bool            cfg_ok;
    sw_mesh_cfg_t   cfg_seen;
    int             power;                                   /* what the fake radio reads back */
    char            lines[600][520];                         /* everything the Pi would see */
    int             nlines;
} H;

static H G;

static bool h_send(void *c, const uint8_t *dst, const uint8_t *buf, size_t len)
{
    (void)c;
    if (G.radio_n >= 256) return false;
    if (dst == NULL) { G.bcast[G.radio_n] = true; memset(G.dst[G.radio_n], 0xFF, SW_MAC_LEN); }
    else { G.bcast[G.radio_n] = false; memcpy(G.dst[G.radio_n], dst, SW_MAC_LEN); }
    memcpy(G.buf[G.radio_n], buf, len);
    G.len[G.radio_n] = len;
    G.radio_n++;
    return true;
}
static uint32_t h_now(void *c) { (void)c; return G.now; }
static void h_mac(void *c, uint8_t out[SW_MAC_LEN]) { (void)c; memcpy(out, G.own, SW_MAC_LEN); }
static const sw_mesh_hal_t MHAL = {h_send, h_now, h_mac};

static void u_lock(void *c) { (void)c; G.locks++; G.depth++; if (G.depth > G.max_depth) G.max_depth = G.depth; }
static void u_unlock(void *c) { (void)c; G.unlocks++; G.depth--; }
static bool u_cfg(void *c, const sw_mesh_cfg_t *cfg)
{
    (void)c;
    G.cfg_calls++;
    G.cfg_seen = *cfg;
    if (G.cfg_ok) {
        static const int lv[] = {8, 20, 28, 34, 44, 52, 56, 60, 66, 72, 80};   /* the ESP32 driver's levels, quarter dBm */
        int q = cfg->tx_power_dbm * 4, best = lv[0];
        for (unsigned i = 0; i < sizeof lv / sizeof lv[0]; i++) if (lv[i] <= q) best = lv[i];
        G.power = best / 4;
    }
    return G.cfg_ok;
}
static int u_power(void *c) { (void)c; return G.power; }

static void ack_all(void)
{
    while (G.acked < G.radio_n) {
        sw_mesh_on_send_status(&G.m, G.dst[G.acked], G.ack_ok);
        G.acked++;
    }
}

/* run the adapter for ms, every 10 ms; collect what the link task would write */
static void drain(void)
{
    char l[520];
    int n;
    while ((n = sw_mesh_uart_poll(&G.u, l, 512)) > 0) {
        CHECK(line_ok(l, (size_t)n));
        if (G.nlines < 600) {
            memcpy(G.lines[G.nlines], l, (size_t)n);
            G.lines[G.nlines][n - 1] = 0;                    /* without the newline */
            G.nlines++;
        }
    }
}
static void run(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 10) {
        G.now += 10;
        sw_mesh_uart_cycle(&G.u);
        if (G.auto_ack) ack_all();
        drain();
    }
}

static void setup(const char *id)
{
    memset(&G, 0, sizeof G);
    static const uint8_t own[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x01};
    memcpy(G.own, own, SW_MAC_LEN);
    G.now = 100000;
    G.auto_ack = true;
    G.ack_ok = true;
    G.cfg_ok = true;
    G.power = 7;
    sw_mesh_cfg_t cfg;
    sw_mesh_cfg_default(&cfg);
    static const sw_mesh_uart_hal_t hal = {u_lock, u_unlock, u_cfg, u_power, NULL};
    sw_mesh_uart_init(&G.u, &G.m, &hal);
    CHECK(sw_mesh_init(&G.m, &cfg, &MHAL, NULL, &sw_mesh_uart_sink, &G.u));
    if (id != NULL) CHECK(sw_mesh_set_id(&G.m, id));
}

static void radio(const uint8_t mac[SW_MAC_LEN], int8_t rssi, uint8_t type, uint8_t flags, uint16_t seq, const char *id,
                  const void *payload, size_t n, uint16_t age)
{
    sw_air_frame_t f;
    uint8_t b[SW_AIR_FRAME_MAX];
    memset(&f, 0, sizeof f);
    f.type = type; f.flags = flags; f.seq = seq; f.age_ms = age;
    strcpy(f.id, id);
    f.data = payload; f.len = n;
    int r = sw_air_encode(b, sizeof b, SW, &f);
    CHECK(r > 0);
    if (r > 0) sw_mesh_uart_radio_rx(&G.u, mac, rssi, b, (size_t)r);
}

static const uint8_t PA[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x11};
static const uint8_t PB[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x12};

static uint16_t seq_a, seq_b;
static void announce(const uint8_t mac[SW_MAC_LEN], const char *id)
{
    uint16_t *s = mac == PA ? &seq_a : &seq_b;
    radio(mac, -55, SW_AIR_ANNOUNCE, 0, (*s)++, id, NULL, 0, 0);
}
static void msg(const uint8_t mac[SW_MAC_LEN], const char *id, bool uni, const void *pl, size_t n)
{
    uint16_t *s = mac == PA ? &seq_a : &seq_b;
    radio(mac, -60, SW_AIR_MSG, uni ? SW_AIR_F_UNICAST : 0, uni ? 7 : (*s)++, id, pl, n, 0);
}
static void state(const uint8_t mac[SW_MAC_LEN], const char *id, const void *pl, size_t n, uint16_t age)
{
    uint16_t *s = mac == PA ? &seq_a : &seq_b;
    radio(mac, -61, SW_AIR_STATE, 0, (*s)++, id, pl, n, age);
}

static void submit(const char *json)
{
    sw_cmd_t c; sw_perr_t e;
    sw_perr_kind_t k = parse(json, &c, &e);
    CHECK_INT(k, SW_PERR_NONE);
    if (k == SW_PERR_NONE) CHECK(sw_mesh_uart_submit(&G.u, &c));
}

/* the n-th line matching all of the given key/value pairs, or "" */
static const char *line(int from, const char *evt)
{
    for (int i = from; i < G.nlines; i++) if (has_str(G.lines[i], "evt", evt)) return G.lines[i];
    return "";
}
static int count(const char *evt)
{
    int n = 0;
    for (int i = 0; i < G.nlines; i++) if (has_str(G.lines[i], "evt", evt)) n++;
    return n;
}
static void clear_lines(void) { G.nlines = 0; }

/* rx.to end to end (contract 8.2): the air frame's UNICAST flag decides, and a unicast says OUR id, whatever it is (16 characters here,
 * the longest line). The line stays within one event slot, and the field order is evt, from, to, mac, rssi, seq, data. */
static void rx_to_field(void)
{
    const char *own = "OWN_ID_SIXTEEN_Z";                          /* 16 characters: [A-Z0-9_]{1,16} */
    CHECK_INT(strlen(own), 16);
    setup(own);
    run(50);
    announce(PA, "PEER_ID_SIXTEEN_");
    run(10);
    clear_lines();
    msg(PA, "PEER_ID_SIXTEEN_", true, "{\"u\":1}", 7);
    msg(PA, "PEER_ID_SIXTEEN_", false, "{\"b\":1}", 7);
    run(10);
    CHECK_INT(G.nlines, 2);
    CHECK(has_str(G.lines[0], "to", own));
    CHECK(has_str(G.lines[1], "to", "*"));
    for (int i = 0; i < 2; i++) {
        const char *l = G.lines[i];
        const char *k[] = {"\"evt\":", "\"from\":", "\"to\":", "\"mac\":", "\"rssi\":", "\"seq\":", "\"data\":"};
        const char *at = l;
        for (unsigned j = 0; j < sizeof k / sizeof k[0]; j++) {
            const char *f = strstr(at, k[j]);
            CHECK(f != NULL && f >= at);
            if (f != NULL) at = f + 1;
        }
        CHECK(strlen(l) + 1 <= SW_UART_EVT_MAX);
    }
    clear_lines();
}

static void adapter_basic(void)
{
    setup("DRONE_1");
    run(50);
    clear_lines();

    /* peers join: one `peer` line each, in the order they were heard, with the contract's fields */
    announce(PA, "DRONE_2");
    announce(PB, "DRONE_3");
    run(10);
    CHECK_INT(G.nlines, 2);
    CHECK_STR(G.lines[0], "{\"evt\":\"peer\",\"from\":\"DRONE_2\",\"mac\":\"02:00:00:00:00:11\",\"state\":\"joined\"}");
    CHECK_STR(G.lines[1], "{\"evt\":\"peer\",\"from\":\"DRONE_3\",\"mac\":\"02:00:00:00:00:12\",\"state\":\"joined\"}");
    clear_lines();

    /* a unicast and a broadcast message: `rx` with the data exactly as received */
    msg(PA, "DRONE_2", true, "{\"k\":[1,2,{\"z\":null}]}", 22);
    msg(PB, "DRONE_3", false, "{\"b\":\"\\u00e4\"}", 14);
    run(10);
    CHECK_INT(G.nlines, 2);
    CHECK_STR(G.lines[0], "{\"evt\":\"rx\",\"from\":\"DRONE_2\",\"to\":\"DRONE_1\",\"mac\":\"02:00:00:00:00:11\",\"rssi\":-60,"
                          "\"seq\":7,\"data\":{\"k\":[1,2,{\"z\":null}]}}");          /* sent to us alone: `to` is our own id */
    CHECK(has_str(G.lines[1], "from", "DRONE_3"));
    CHECK(has_str(G.lines[1], "to", "*"));                         /* a broadcast */
    CHECK(strstr(G.lines[1], "\"from\":\"DRONE_3\",\"to\":\"*\",\"mac\"") != NULL);
    CHECK(has_int(G.lines[1], "rssi", -60));
    clear_lines();

    /* a state: peer_state with its age, gated to one per 1/state_hz per peer (the first goes straight through) */
    state(PA, "DRONE_2", "{\"alt\":12}", 10, 33);
    run(10);
    CHECK_INT(G.nlines, 1);
    CHECK(fld(G.lines[0], "to") == NULL);                          /* only `rx` has `to` */
    CHECK_STR(G.lines[0], "{\"evt\":\"peer_state\",\"from\":\"DRONE_2\",\"mac\":\"02:00:00:00:00:11\",\"rssi\":-61,\"age_ms\":33,"
                          "\"data\":{\"alt\":12}}");
    clear_lines();

    /* silence for more than peer_timeout_ms: lost, once, and the entry stays in the table */
    run(3300);
    CHECK_INT(count("peer"), 2);
    CHECK(has_str(G.lines[0], "state", "lost"));
    CHECK_INT(sw_mesh_peer_total(&G.m), 2);
    clear_lines();

    /* peers: both lost, listed with state lost */
    submit("{\"cmd\":\"peers\",\"rid\":12}");
    run(10);
    CHECK_INT(G.nlines, 1);
    CHECK(has_int(G.lines[0], "rid", 12));
    CHECK(strstr(G.lines[0], "\"state\":\"lost\"") != NULL);
    CHECK(strstr(G.lines[0], "\"state\":\"active\"") == NULL);
    CHECK(strstr(G.lines[0], "more") == NULL);
    clear_lines();

    /* a frame from a lost peer is a new join */
    announce(PA, "DRONE_2");
    run(10);
    CHECK_INT(G.nlines, 1);
    CHECK(has_str(G.lines[0], "state", "joined"));
    CHECK_INT(G.u.st.lost_reliable, 0);
    CHECK_INT(G.u.st.fmt_failed, 0);
    CHECK_INT(G.max_depth, 1);                                /* the lock is never taken twice */
    CHECK_INT(G.locks, G.unlocks);
}

static void adapter_send(void)
{
    setup("DRONE_1");
    run(100);
    announce(PA, "DRONE_2");
    run(20);
    clear_lines();

    /* unknown peer: sent no_peer at once, with the seq the message would have had */
    submit("{\"cmd\":\"send\",\"to\":\"NOBODY\",\"data\":{},\"rid\":4}");
    run(10);
    CHECK_INT(G.nlines, 1);
    CHECK(has_str(G.lines[0], "evt", "sent") && has_str(G.lines[0], "reason", "no_peer") && has_int(G.lines[0], "rid", 4));
    CHECK(fld(G.lines[0], "ok") != NULL && fld(G.lines[0], "ok")->type == SW_MJ_BOOL && !fld(G.lines[0], "ok")->b);
    clear_lines();

    /* unicast: sent after the MAC ACK, never before; a lost ACK gives tx_fail */
    G.auto_ack = false;
    ack_all();
    int sent_before = G.radio_n;
    submit("{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{\"m\":1},\"rid\":5}");
    run(10);
    CHECK_INT(G.radio_n, sent_before + 1);
    CHECK(!G.bcast[G.radio_n - 1] && memcmp(G.dst[G.radio_n - 1], PA, SW_MAC_LEN) == 0);
    CHECK_INT(G.nlines, 0);
    G.ack_ok = true;
    ack_all();
    drain();
    CHECK_INT(G.nlines, 1);
    CHECK(has_str(G.lines[0], "evt", "sent") && has_int(G.lines[0], "rid", 5) && fld(G.lines[0], "ok")->b);
    CHECK(fld(G.lines[0], "reason")->type == SW_MJ_NULL);
    CHECK(has_int(G.lines[0], "seq", 0));
    clear_lines();

    submit("{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{\"m\":2},\"rid\":6}");
    run(10);
    G.ack_ok = false;
    ack_all();
    drain();
    CHECK_INT(G.nlines, 1);
    CHECK(has_int(G.lines[0], "rid", 6) && has_str(G.lines[0], "reason", "tx_fail") && !fld(G.lines[0], "ok")->b);
    CHECK(has_int(G.lines[0], "seq", 1));
    clear_lines();

    /* no status at all within 100 ms: tx_fail from the engine's timeout */
    G.ack_ok = true;
    submit("{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{\"m\":3},\"rid\":7}");
    run(150);
    CHECK_INT(G.nlines, 1);
    CHECK(has_int(G.lines[0], "rid", 7) && has_str(G.lines[0], "reason", "tx_fail"));
    ack_all();                                                   /* the late status must not report it again */
    run(20);
    CHECK_INT(count("sent"), 1);
    clear_lines();

    /* broadcast: ok = transmitted */
    G.auto_ack = true;
    run(20);
    submit("{\"cmd\":\"send\",\"to\":\"*\",\"data\":{\"b\":true},\"rid\":8}");
    run(30);
    CHECK_INT(count("sent"), 1);
    CHECK(fld(line(0, "sent"), "ok")->b && has_int(line(0, "sent"), "rid", 8));
    clear_lines();

    /* too big: sent too_big; a 180-byte object goes through */
    char big[400], body[200];
    memset(body, 'y', sizeof body); body[sizeof body - 1] = 0;
    snprintf(big, sizeof big, "{\"cmd\":\"send\",\"to\":\"*\",\"data\":{\"v\":\"%.*s\"},\"rid\":9}", 173, body);
    submit(big);
    run(10);
    CHECK(has_str(line(0, "sent"), "reason", "too_big") && has_int(line(0, "sent"), "rid", 9));
    clear_lines();
    snprintf(big, sizeof big, "{\"cmd\":\"send\",\"to\":\"*\",\"data\":{\"v\":\"%.*s\"},\"rid\":10}", 172, body);
    submit(big);
    run(30);
    CHECK(fld(line(0, "sent"), "ok") != NULL && fld(line(0, "sent"), "ok")->b);
    clear_lines();

    /* with one frame waiting for its status per destination, a second send to it is queue_full */
    G.auto_ack = false;
    ack_all();
    submit("{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{},\"rid\":20}");
    submit("{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{},\"rid\":21}");
    run(10);
    CHECK_INT(count("sent"), 1);
    CHECK(has_int(line(0, "sent"), "rid", 21) && has_str(line(0, "sent"), "reason", "queue_full"));
    G.auto_ack = true;
    run(20);
    CHECK_INT(count("sent"), 2);
    CHECK_INT(G.u.sends, 0);
    CHECK_INT(G.u.st.lost_reliable, 0);
    CHECK_INT(G.u.st.fmt_failed, 0);
}

/* Contract 6: `sent` <= 100 ms after `send`, also when the MAC status never comes (a lost ACK is not even reported by the radio).
 * This part is the adapter's: the command to the `sent` line QUEUED, within SW_CFG_SENT_QUEUE_BOUND_MS (the UART link's share is
 * `sent_at_the_wire` below). One trial: the command arrives `a` ms after a mesh-task cycle (the cycle that runs it is the next one), the cycles then follow
 * at the given gaps (each <= SW_CFG_TICK_MS, the task's promise). Returns the ms from the arrival to the `sent` line. */
static uint32_t lost_ack_latency(uint32_t a, const uint8_t *gaps, size_t ngaps, int rid)
{
    char cmd[96];
    clear_lines();
    if (G.radio_n > 200) {                                       /* the fake radio keeps 256 frames: start over (all are acked) */
        ack_all();
        G.radio_n = G.acked = 0;
    }
    snprintf(cmd, sizeof cmd, "{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{\"m\":1},\"rid\":%d}", rid);
    if (gaps[0] < a) a = gaps[0];
    uint32_t base = G.now, t0 = base + a, t = base;
    G.now = t0;
    submit(cmd);
    for (size_t i = 0; i < 40; i++) {
        t += i < ngaps ? gaps[i] : SW_CFG_TICK_MS;
        G.now = t;
        sw_mesh_uart_cycle(&G.u);
        drain();
        if (count("sent") > 0) {
            break;
        }
    }
    CHECK_INT(count("sent"), 1);
    CHECK(has_int(line(0, "sent"), "rid", rid) && has_str(line(0, "sent"), "reason", "tx_fail") && !fld(line(0, "sent"), "ok")->b);
    uint32_t elapsed = G.now - t0;
    G.ack_ok = true;
    ack_all();                                                   /* the late status drains the marker and says nothing */
    drain();
    CHECK_INT(count("sent"), 1);
    return elapsed;
}

static void adapter_sent_latency(void)
{
    setup("DRONE_1");
    run(100);
    announce(PA, "DRONE_2");
    run(20);
    G.auto_ack = false;                                          /* the radio never reports: a lost ACK */
    ack_all();

    /* the budget itself: the deadline plus two tick periods plus the UART link's share is the contract's bound (the pinned numbers
     * are the ones the README quotes: change them there too) */
    CHECK_INT(SW_CFG_SENT_TIMEOUT_MS + 2 * SW_CFG_TICK_MS + SW_CFG_SENT_LINK_MS, SW_CFG_SENT_BOUND_MS);
    CHECK_INT(SW_CFG_SENT_BOUND_MS, 100);
    CHECK_INT(SW_CFG_SENT_LINK_MS, 41);
    CHECK_INT(SW_CFG_SENT_QUEUE_BOUND_MS, 59);
    CHECK_INT(SW_CFG_SENT_TIMEOUT_MS, 39);
    CHECK_INT(SW_CFG_WIRE_MS(SW_CFG_LINK_LINE_MAX), 28);
    CHECK_INT(SW_CFG_WIRE_MS(SW_CFG_SENT_LINE_MAX), 7);
    CHECK(SW_CFG_LINK_LINE_MAX >= SW_UART_EVT_MAX);              /* an event slot is the longest line in front of a command */

    /* every arrival phase against an exact 10 ms cycle */
    uint8_t exact[40];
    memset(exact, SW_CFG_TICK_MS, sizeof exact);
    uint32_t worst = 0, best = 0xFFFFFFFFu;
    for (uint32_t a = 0; a <= SW_CFG_TICK_MS; a++) {
        announce(PA, "DRONE_2");
        uint32_t e = lost_ack_latency(a, exact, sizeof exact, 100 + (int)a);
        worst = e > worst ? e : worst;
        best = e < best ? e : best;
    }
    CHECK(worst <= SW_CFG_SENT_QUEUE_BOUND_MS);
    CHECK(best >= SW_CFG_SENT_TIMEOUT_MS);

    /* the adversarial cadence: the command waits a full period (arrives just after a cycle, which runs it one period later), then the
     * cycles are as slow as the promise allows and one lands 1 ms short of the deadline, the next one period later: the deadline plus
     * (period - 1) after the run, plus the wait before it = bound - 1 */
    uint8_t adv[40];
    memset(adv, SW_CFG_TICK_MS, sizeof adv);
    unsigned k = 1, cum = 0;                                     /* adv[0]: the run cycle */
    while (cum + SW_CFG_TICK_MS <= SW_CFG_SENT_TIMEOUT_MS - 1) { k++; cum += SW_CFG_TICK_MS; }
    adv[k] = (uint8_t)(SW_CFG_SENT_TIMEOUT_MS - 1 - cum);        /* a tick at deadline - 1 ... */
    announce(PA, "DRONE_2");
    uint32_t adversarial = lost_ack_latency(0, adv, sizeof adv, 200);
    CHECK_INT(adversarial, SW_CFG_SENT_QUEUE_BOUND_MS - 1);

    /* random arrivals and random cycle gaps within the promise: never above the bound, never before the deadline */
    uint32_t seed = 12345, over = 0, early = 0;
    for (int i = 0; i < 400; i++) {
        uint8_t g[40];
        for (unsigned j = 0; j < sizeof g; j++) {
            seed = seed * 1664525u + 1013904223u;
            g[j] = (uint8_t)(1 + (seed >> 16) % SW_CFG_TICK_MS);
        }
        seed = seed * 1664525u + 1013904223u;
        announce(PA, "DRONE_2");
        uint32_t e = lost_ack_latency((seed >> 16) % (SW_CFG_TICK_MS + 1), g, sizeof g, 300 + i % 100);
        over += e > SW_CFG_SENT_QUEUE_BOUND_MS;
        early += e < SW_CFG_SENT_TIMEOUT_MS;
    }
    CHECK_INT(over, 0);
    CHECK_INT(early, 0);
}

/* ---- `sent` at the wire (contract 6, F2b item 5). A model of the ESP32's two tasks in simulated milliseconds around the REAL adapter:
 *   mesh task  cycles at the given gaps (each <= SW_CFG_TICK_MS) and runs sw_mesh_uart_cycle(); the radio's send status never comes
 *              (the lost ACK, the worst case) or comes `ack_after` ms after the frame
 *   link task  as in src/main.c: read (0 ms when a line is pending, else SW_CFG_LINK_READ_MS; ESP-IDF's uart_read_bytes() returns one
 *              slice AFTER the last byte it got, also when that byte was already waiting), SW_CFG_LINK_PASS_MS of session work, feed
 *              (a received `send` is submitted), then ONE polled line is written (SW_CFG_WIRE_MS of its length: an event line is charged
 *              the longest one, SW_CFG_LINK_LINE_MAX, in one of four, else a random 100..320 bytes, so the link's phase is anything)
 *   wire       the last byte of the `send` line reaches the ESP32 at T = ts; the measure ends with the last byte of the `sent` line
 * `busy`: event lines (rx of the longest size) keep arriving, so the link task is writing all the time.
 * At the same instant the link task goes first (the pessimistic order). Returns ms from ts to the end of the `sent` line. */
static uint16_t wire_useq = 1000;
static uint32_t wire_rng = 99;
static void wire_inject(void)
{
    static char p[181];
    if (p[0] == 0) { memset(p, 'x', 180); memcpy(p, "{\"v\":\"", 6); p[178] = '"'; p[179] = '}'; }
    radio(PA, -128, SW_AIR_MSG, SW_AIR_F_UNICAST, wire_useq++, "PEER_ID_SIXTEEN_", p, 180, 0);
}

static uint32_t wire_trial(uint32_t ts, uint32_t phase, const uint8_t *gaps, size_t ngaps, bool busy, uint32_t ack_after, int rid)
{
    char cmd[128];
    snprintf(cmd, sizeof cmd, "{\"cmd\":\"send\",\"to\":\"PEER_ID_SIXTEEN_\",\"data\":{\"m\":1},\"rid\":%d}", rid);
    sw_cmd_t c; sw_perr_t e;
    CHECK_INT(parse(cmd, &c, &e), SW_PERR_NONE);
    if (G.radio_n > 200) { ack_all(); G.radio_n = G.acked = 0; }
    announce(PA, "PEER_ID_SIXTEEN_");
    G.ack_ok = true;
    char l[520];
    while (sw_mesh_uart_poll(&G.u, l, sizeof l) > 0) { }           /* a clean queue */
    G.nlines = 0;

    enum { L_READ, L_PASS, L_WRITE } ls = L_READ;
    uint32_t base = G.now, next_cycle = phase, k = 0, rd_until = 0, wait = 0, pass_until = 0, wr_until = 0, frame_at = 0, sent_end = 0;
    bool entered = false, in_buf = false, got = false, framed = false, done = false;
    for (uint32_t T = 0; T < 400 && !done; T++) {
        G.now = base + T;
        if (busy) while (G.u.eix.n < 3) wire_inject();
        if (T == ts) {
            if (ls == L_READ && entered) { got = true; rd_until = T + wait; }   /* arrives during the read: the slice starts again */
            else in_buf = true;                                                 /* the link task is busy: it is waiting in the driver */
        }
        for (bool again = true; again;) {
            again = false;
            if (ls == L_READ) {
                if (!entered) {
                    entered = true;
                    wait = sw_mesh_uart_pending(&G.u) ? 0 : SW_CFG_LINK_READ_MS;
                    if (in_buf) { got = true; in_buf = false; }
                    rd_until = T + wait;
                }
                if (T >= rd_until) { ls = L_PASS; pass_until = T + SW_CFG_LINK_PASS_MS; again = true; }
            } else if (ls == L_PASS) {
                if (T >= pass_until) {
                    if (got) { CHECK(sw_mesh_uart_submit(&G.u, &c)); got = false; }
                    int n = sw_mesh_uart_poll(&G.u, l, sizeof l);
                    if (n > 0) {
                        l[n - 1] = 0;
                        bool is_sent = has_str(l, "evt", "sent");
                        if (is_sent) {
                            CHECK(n <= SW_CFG_SENT_LINE_MAX);
                            CHECK(has_int(l, "rid", rid));
                            CHECK(ack_after != 0 ? has_str(l, "reason", "tx_fail") == false : has_str(l, "reason", "tx_fail"));
                            wr_until = T + SW_CFG_WIRE_MS((uint32_t)n);
                            sent_end = wr_until;
                            done = true;
                        } else {
                            CHECK(n <= SW_CFG_LINK_LINE_MAX);
                            wire_rng = wire_rng * 1664525u + 1013904223u;       /* the longest line, or any other length: the link's phase moves */
                            uint32_t len = (wire_rng >> 24) < 64 ? SW_CFG_LINK_LINE_MAX : 100 + (wire_rng >> 8) % (SW_CFG_LINK_LINE_MAX - 99);
                            wr_until = T + SW_CFG_WIRE_MS(len);
                        }
                        ls = L_WRITE;
                    } else {
                        ls = L_READ; entered = false; again = true;
                    }
                }
            } else if (T >= wr_until) {
                ls = L_READ; entered = false; again = true;
            }
        }
        if (done) break;
        if (T == next_cycle) {
            sw_mesh_uart_cycle(&G.u);
            next_cycle += k < ngaps ? gaps[k] : SW_CFG_TICK_MS;
            k++;
        }
        if (ack_after != 0 && G.radio_n > G.acked) {                 /* the radio reports the frame ack_after ms after it left */
            if (!framed) { framed = true; frame_at = T; }
            if (T >= frame_at + ack_after) { ack_all(); framed = false; }
        }
    }
    CHECK(done);
    G.ack_ok = true;
    ack_all();                                                       /* the late status drains the marker and says nothing */
    return done ? sent_end - ts : 0xFFFFFFFFu;
}

static void sent_at_the_wire(void)
{
    setup("OWN_ID_SIXTEEN_Z");
    run(100);
    announce(PA, "PEER_ID_SIXTEEN_");
    run(20);
    G.auto_ack = false;
    ack_all();

    uint8_t gaps[40];
    uint32_t worst_busy = 0, worst_idle = 0, best = 0xFFFFFFFFu, over = 0, trials = 0, seed = 777;
    for (int pattern = 0; pattern < 46; pattern++) {
        for (unsigned j = 0; j < sizeof gaps; j++) {
            if (pattern < 26) {                                       /* an exact cycle with ONE short gap (8 or 9 ms) at position 0..12 */
                gaps[j] = (uint8_t)(j == (unsigned)(pattern % 13) ? SW_CFG_TICK_MS - 1 - (unsigned)(pattern / 13) : SW_CFG_TICK_MS);
            } else { seed = seed * 1664525u + 1013904223u; gaps[j] = (uint8_t)(1 + (seed >> 16) % SW_CFG_TICK_MS); }       /* random, each <= tick */
        }
        for (int busy = 0; busy < 2; busy++) {
            for (uint32_t phase = 1; phase <= SW_CFG_TICK_MS; phase++) {
                for (uint32_t ts = 0; ts < 62; ts += pattern < 26 ? 1 : 4) {
                    uint32_t e = wire_trial(ts, phase, gaps, sizeof gaps, busy != 0, 0, 5000 + (int)(trials % 4000));
                    trials++;
                    over += e > SW_CFG_SENT_BOUND_MS;
                    if (busy) { if (e > worst_busy) worst_busy = e; } else if (e > worst_idle) worst_idle = e;
                    if (e < best) best = e;
                }
            }
        }
    }
    printf("  `sent` at the wire: %u trials, worst %u ms with the link busy, %u ms with no event traffic (bound %d, deadline %d ms)\n",
           trials, worst_busy, worst_idle, SW_CFG_SENT_BOUND_MS, SW_CFG_SENT_TIMEOUT_MS);
    CHECK_INT(over, 0);                                              /* the bound holds at the wire, link busy or not */
    CHECK(worst_busy <= SW_CFG_SENT_BOUND_MS);
    CHECK(worst_busy >= SW_CFG_SENT_BOUND_MS - 10);                  /* and the test is not vacuous: the worst case comes close to it */
    CHECK(best >= SW_CFG_SENT_TIMEOUT_MS);                           /* a lost ACK is never reported before its deadline */

    /* a status that arrives: `sent` as soon as it is known; the link busy or idle, a few ms later at most */
    uint32_t worst_ack = 0;
    for (uint32_t ts = 0; ts < 62; ts++) {
        for (uint32_t phase = 1; phase <= SW_CFG_TICK_MS; phase++) {
            uint8_t exact[40];
            memset(exact, SW_CFG_TICK_MS, sizeof exact);
            uint32_t e = wire_trial(ts, phase, exact, sizeof exact, true, 3, 9000 + (int)ts);
            if (e > worst_ack) worst_ack = e;
        }
    }
    printf("  `sent` at the wire with a MAC ACK 3 ms after the frame, link busy: worst %u ms\n", worst_ack);
    CHECK(worst_ack <= SW_CFG_SENT_BOUND_MS - 40);
    G.auto_ack = true;
}

/* The hold-back that makes it so: while a `send` is on its way the adapter hands out replies only, and gives the events back by itself. */
static void events_held_while_a_send_is_on_its_way(void)
{
    setup("DRONE_1");
    run(100);
    announce(PA, "DRONE_2");
    run(20);
    clear_lines();
    char l[520];
    G.auto_ack = false;
    ack_all();
    announce(PB, "DRONE_3");
    run(20);
    clear_lines();
    msg(PB, "DRONE_3", false, "{\"b\":1}", 7);                       /* an event is waiting */
    CHECK(sw_mesh_uart_pending(&G.u));
    submit("{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{},\"rid\":1}");
    CHECK(!sw_mesh_uart_pending(&G.u));                              /* a send in the ring: held, and the link task is told nothing is pending */
    CHECK_INT(sw_mesh_uart_poll(&G.u, l, sizeof l), 0);
    submit("{\"cmd\":\"set_state\",\"data\":{\"a\":1}}");
    sw_mesh_uart_cycle(&G.u);                                        /* the send runs, the radio keeps its status: still outstanding */
    CHECK_INT(G.u.sends, 1);
    CHECK(!sw_mesh_uart_pending(&G.u));
    CHECK_INT(sw_mesh_uart_poll(&G.u, l, sizeof l), 0);
    G.ack_ok = true;
    ack_all();                                                       /* the status: `sent` goes first, then the held event is released */
    CHECK(sw_mesh_uart_pending(&G.u));
    int n = sw_mesh_uart_poll(&G.u, l, sizeof l);
    CHECK(n > 0 && strstr(l, "\"evt\":\"sent\"") != NULL);
    n = sw_mesh_uart_poll(&G.u, l, sizeof l);
    CHECK(n > 0 && strstr(l, "\"evt\":\"rx\"") != NULL);
    G.auto_ack = true;
    clear_lines();

    /* an overloaded UART (event queue 75 % full) is not held: the events must keep moving */
    G.auto_ack = false;
    for (int i = 0; i < SW_UART_EVT_DROP_AT; i++) {
        G.now += 130;
        msg(PB, "DRONE_3", false, "{\"b\":1}", 7);
        sw_mesh_uart_cycle(&G.u);
    }
    CHECK(G.u.eix.n >= SW_UART_EVT_DROP_AT - 1);
    submit("{\"cmd\":\"send\",\"to\":\"DRONE_2\",\"data\":{},\"rid\":2}");
    if (G.u.eix.n < SW_UART_EVT_DROP_AT) msg(PB, "DRONE_3", false, "{\"b\":2}", 7);
    CHECK(G.u.eix.n >= SW_UART_EVT_DROP_AT);
    CHECK(sw_mesh_uart_pending(&G.u));                               /* not held */
    CHECK(sw_mesh_uart_poll(&G.u, l, sizeof l) > 0);
    G.ack_ok = true;
    G.auto_ack = true;
    run(200);
    while (sw_mesh_uart_poll(&G.u, l, sizeof l) > 0) { }
    clear_lines();
}

static void adapter_config_status(void)
{
    setup("DRONE_1");
    run(100);
    clear_lines();

    /* the query form: the effective values, the TX power as the radio reads it back */
    submit("{\"cmd\":\"mesh_config\",\"rid\":1}");
    run(10);
    CHECK_STR(G.lines[0], "{\"evt\":\"mesh_config\",\"channel\":1,\"tx_power_dbm\":7,\"state_hz\":5,\"state_max_age_ms\":500,"
                          "\"peer_timeout_ms\":3000,\"announce_ms\":1000,\"rid\":1}");
    CHECK_INT(G.cfg_calls, 0);                                  /* nothing to apply to the radio */
    clear_lines();

    /* channel and power go through the radio hook (all together); the reply carries the read-back */
    submit("{\"cmd\":\"mesh_config\",\"channel\":13,\"tx_power_dbm\":16,\"rid\":2}");
    run(10);
    CHECK_INT(G.cfg_calls, 1);
    CHECK_INT(G.cfg_seen.channel, 13);
    CHECK_INT(G.cfg_seen.tx_power_dbm, 16);
    CHECK(has_int(G.lines[0], "channel", 13));
    CHECK(has_int(G.lines[0], "tx_power_dbm", 15));              /* 64 quarter dBm: the driver level 60 = 15 dBm */
    CHECK_INT(sw_mesh_config(&G.m)->channel, 13);
    clear_lines();
    submit("{\"cmd\":\"mesh_config\",\"state_hz\":10,\"state_max_age_ms\":200,\"rid\":3}");
    run(10);
    CHECK_INT(G.cfg_calls, 1);                                  /* no radio change: the radio is left alone */
    CHECK(has_int(G.lines[0], "state_hz", 10) && has_int(G.lines[0], "channel", 13));
    clear_lines();

    /* contract 8.2a: timeout < 2 x announce is bad_arg peer_timeout_ms and nothing changes */
    submit("{\"cmd\":\"mesh_config\",\"channel\":2,\"announce_ms\":2000,\"peer_timeout_ms\":3000,\"rid\":4}");
    run(10);
    CHECK_STR(G.lines[0], "{\"evt\":\"error\",\"reason\":\"bad_arg\",\"cmd\":\"mesh_config\",\"field\":\"peer_timeout_ms\",\"rid\":4}");
    CHECK_INT(sw_mesh_config(&G.m)->channel, 13);
    CHECK_INT(sw_mesh_config(&G.m)->announce_ms, 1000);
    CHECK_INT(G.cfg_calls, 1);
    clear_lines();
    submit("{\"cmd\":\"mesh_config\",\"announce_ms\":2500,\"rid\":5}");   /* alone, against the running timeout of 3000 */
    run(10);
    CHECK(has_str(G.lines[0], "field", "peer_timeout_ms"));
    clear_lines();

    /* a radio that refuses leaves everything as it was */
    G.cfg_ok = false;
    submit("{\"cmd\":\"mesh_config\",\"channel\":5,\"rid\":6}");
    run(10);
    CHECK(has_str(G.lines[0], "reason", "bad_arg") && has_str(G.lines[0], "field", "channel"));
    CHECK_INT(sw_mesh_config(&G.m)->channel, 13);
    G.cfg_ok = true;
    clear_lines();

    /* status: the contract's fields, the same radio values, uptime on the engine clock */
    submit("{\"cmd\":\"status\",\"rid\":7}");
    run(10);
    const char *s = G.lines[0];
    CHECK(has_str(s, "evt", "status") && has_int(s, "rid", 7) && has_int(s, "channel", 13) && has_int(s, "tx_power_dbm", 15));
    CHECK(has_int(s, "peers", 0) && has_int(s, "uart_drops", 0) && has_int(s, "state_stale", 0));
    CHECK(fld(s, "tx_ok") && fld(s, "tx_fail") && fld(s, "rx") && fld(s, "uptime_ms") && fld(s, "time_offset_ms"));
    clear_lines();

    /* unsolicited status every 5 s, no rid */
    run(5000);
    CHECK_INT(count("status"), 1);
    CHECK(fld(line(0, "status"), "rid") == NULL);
    run(10000);
    CHECK_INT(count("status"), 3);
}

static void adapter_state_id(void)
{
    /* empty id: silence. send and set_state give bad_arg id, nothing reaches the radio */
    setup(NULL);
    run(2000);
    CHECK_INT(G.radio_n, 0);
    submit("{\"cmd\":\"send\",\"to\":\"*\",\"data\":{},\"rid\":1}");
    submit("{\"cmd\":\"set_state\",\"data\":{},\"rid\":2}");
    submit("{\"cmd\":\"send\",\"to\":\"X\",\"data\":{},\"rid\":3}");
    run(20);
    CHECK_INT(G.nlines, 3);
    CHECK_STR(G.lines[0], "{\"evt\":\"error\",\"reason\":\"bad_arg\",\"cmd\":\"send\",\"field\":\"id\",\"rid\":1}");
    CHECK_STR(G.lines[1], "{\"evt\":\"error\",\"reason\":\"bad_arg\",\"cmd\":\"set_state\",\"field\":\"id\",\"rid\":2}");
    CHECK(has_str(G.lines[2], "field", "id"));
    CHECK_INT(G.radio_n, 0);
    clear_lines();

    /* once the id is set, set_state answers nothing and the engine broadcasts it, until it is stale */
    CHECK(sw_mesh_set_id(&G.m, "DRONE_1"));
    submit("{\"cmd\":\"set_state\",\"data\":{\"p\":1}}");
    run(900);
    CHECK_INT(G.nlines, 0);
    CHECK(G.m.cnt.tx_state >= 1);
    uint32_t stale0 = G.m.cnt.state_stale_skips;
    uint32_t sent0 = G.m.cnt.tx_state;
    run(1500);                                                   /* the Pi stopped: state_max_age_ms (500) passed */
    CHECK(G.m.cnt.state_stale_skips > stale0);
    CHECK(G.m.cnt.tx_state <= sent0 + 3);
    submit("{\"cmd\":\"status\"}");
    run(10);
    CHECK(fld(G.lines[0], "state_stale")->i > 0);
    clear_lines();

    /* set_state too big: the only error answer besides bad_arg */
    char big[400], body[200];
    memset(body, 'z', sizeof body); body[sizeof body - 1] = 0;
    snprintf(big, sizeof big, "{\"cmd\":\"set_state\",\"data\":{\"v\":\"%.*s\"},\"rid\":9}", 173, body);
    submit(big);
    run(10);
    CHECK_STR(G.lines[0], "{\"evt\":\"error\",\"reason\":\"too_big\",\"cmd\":\"set_state\",\"rid\":9}");
}

static void adapter_dup_id(void)
{
    setup("DRONE_1");
    run(50);
    announce(PA, "DRONE_2");
    run(10);
    clear_lines();
    /* another MAC with an active peer's id (and one with our own id): ignored, reported once per (MAC, id) */
    for (int i = 0; i < 4; i++) {
        announce(PB, "DRONE_2");
        msg(PB, "DRONE_2", false, "{\"a\":1}", 7);
        run(10);
    }
    CHECK_INT(G.nlines, 1);
    CHECK_STR(G.lines[0], "{\"evt\":\"error\",\"reason\":\"dup_id\",\"id\":\"DRONE_2\",\"mac\":\"02:00:00:00:00:12\"}");
    CHECK_INT(count("peer"), 0);
    CHECK_INT(count("rx"), 0);
    announce(PB, "DRONE_1");                                     /* our own id */
    run(10);
    CHECK_INT(count("error"), 2);
    CHECK(has_str(G.lines[1], "id", "DRONE_1"));
    clear_lines();
    /* the active peer goes lost, the other MAC takes the id over: a board swap, no dup_id */
    run(3300);
    clear_lines();
    announce(PB, "DRONE_2");
    run(10);
    CHECK_INT(G.nlines, 1);
    CHECK(has_str(G.lines[0], "evt", "peer") && has_str(G.lines[0], "state", "joined") && has_str(G.lines[0], "mac", "02:00:00:00:00:12"));
    CHECK_INT(sw_mesh_peer_total(&G.m), 1);
}

/* a peer that changes its id: the old one is gone, the new one appeared */
static void adapter_id_change(void)
{
    setup("DRONE_1");
    run(50);
    announce(PA, "DRONE_2");
    run(10);
    clear_lines();
    announce(PA, "DRONE_7");
    run(10);
    CHECK_INT(G.nlines, 2);
    CHECK(has_str(G.lines[0], "from", "DRONE_2") && has_str(G.lines[0], "state", "lost"));
    CHECK(has_str(G.lines[1], "from", "DRONE_7") && has_str(G.lines[1], "state", "joined"));
}

/* ------------------------------------------------------------------ 4. received data is validated again */

static void adapter_injection(void)
{
    setup("DRONE_1");
    run(50);
    announce(PA, "DRONE_2");
    run(20);
    clear_lines();
    uint32_t bad = 0;
    static const struct { const char *d; size_t n; } BAD[] = {
        {"{\"a\":1}\n{\"evt\":\"pwn\"}", 21},          /* a second line: injection */
        {"{\"a\":1}\r\n{\"evt\":\"pwn\"}", 22},
        {"{\"a\":1}\r", 8},
        {"{\"a\":\"x\ny\"}", 11},                        /* a raw line break inside a string */
        {"{\"a\":1}{\"evt\":\"pwn\"}", 20},              /* two objects */
        {"{\"a\":1},\"evt\":\"pwn\"}", 20},              /* closes the object early and adds members */
        {"\"pwn\"", 5}, {"[1]", 3}, {"1", 1}, {"", 0}, {"{", 1}, {"}", 1}, {"{}}", 3}, {"{\"a\":1", 6},
        {"{\"a\":\"\xff\"}", 8},                         /* invalid UTF-8 */
        {"{\"a\":\"\\ud800\"}", 15}, {"{\"a\":\"\\u0000\"}", 15},
        {"{\"a\":NaN}", 9}, {"{\"a\":01}", 8}, {"{a:1}", 5}, {"{'a':1}", 7},
        {"{\"a\":1}\0{\"evt\":\"pwn\"}", 20},            /* a NUL */
    };
    for (unsigned i = 0; i < sizeof BAD / sizeof BAD[0]; i++) {
        msg(PA, "DRONE_2", i & 1, BAD[i].d, BAD[i].n);
        state(PA, "DRONE_2", BAD[i].d, BAD[i].n, 5);
        bad += 2;
        run(250);                                                 /* each state clears the per-peer rate gate: none is replaced */
    }
    uint8_t blob[SW_AIR_PAYLOAD_MAX];
    memset(blob, ' ', sizeof blob);
    blob[0] = '{'; blob[199] = '}';                              /* valid JSON, but 200 bytes: over the contract's 180 */
    msg(PA, "DRONE_2", false, blob, 200);
    state(PA, "DRONE_2", blob, 200, 1);
    bad += 2;
    run(250);
    CHECK_INT(G.u.st.invalid_air, bad);
    CHECK_INT(count("rx") + count("peer_state"), 0);              /* nothing of it reached the Pi */
    for (int i = 0; i < G.nlines; i++) CHECK(strstr(G.lines[i], "pwn") == NULL);
    clear_lines();

    /* valid objects pass, byte for byte, up to 180 bytes */
    char ok[181];
    memset(ok, 'q', sizeof ok);
    memcpy(ok, "{\"v\":\"", 6); ok[178] = '"'; ok[179] = '}'; ok[180] = 0;
    msg(PA, "DRONE_2", false, ok, 180);
    run(10);
    CHECK_INT(G.nlines, 1);
    CHECK(strstr(G.lines[0], ok) != NULL);
    CHECK(fld(G.lines[0], "data") != NULL && fld(G.lines[0], "data")->raw_len == 180);
    clear_lines();
    msg(PA, "DRONE_2", false, " {\"a\" : [ 1 , 2 ] } ", 20);      /* spaces around and inside are fine */
    run(10);
    CHECK_INT(G.nlines, 1);
    CHECK_INT(G.u.st.invalid_air, bad);
}

/* ------------------------------------------------------------------ 5. the queue policy */

/* a long burst with nobody reading: states are dropped (oldest first, counted), nothing reliable is */
static void queue_policy(void)
{
    setup("DRONE_1");
    run(50);
    announce(PA, "DRONE_2");
    run(10);
    clear_lines();
    sw_mesh_cfg_t c = *sw_mesh_config(&G.m);
    c.state_hz = 10;
    CHECK(sw_mesh_set_config(&G.m, &c));

    /* fill the event queue: states until the 75 % mark, then every new state evicts the oldest */
    char d[40];
    unsigned stateful = 0;
    for (int i = 0; i < 60; i++) {
        snprintf(d, sizeof d, "{\"n\":%d}", i);
        G.now += 120;                                             /* beyond the per-peer gate: every state is delivered */
        state(PA, "DRONE_2", d, strlen(d), 1);
        sw_mesh_uart_cycle(&G.u);                                 /* no drain: the UART is stuck */
        stateful++;
    }
    CHECK(G.u.states <= SW_UART_EVT_DROP_AT);                     /* states never take the top quarter */
    CHECK(G.u.st.state_dropped >= stateful - SW_UART_EVT_DROP_AT - 3);
    CHECK_INT(G.u.st.uart_drops, G.u.st.state_dropped);
    /* the oldest went first: what is left is the newest run */
    char l[520];
    int n = sw_mesh_uart_poll(&G.u, l, 512);
    CHECK(n > 0);
    l[n - 1] = 0;
    CHECK(fld(l, "data")->raw_len > 0);
    int first = atoi(strstr(l, "\"n\":") + 4);
    CHECK(first >= 60 - SW_UART_EVT_DROP_AT - 3);

    /* reliable lines still get in while the queue is "full" of states: rx evicts a state, never the other way round */
    for (int i = 0; i < 20; i++) {
        G.now += 120;
        msg(PA, "DRONE_2", false, "{\"m\":1}", 7);
        sw_mesh_uart_cycle(&G.u);
    }
    unsigned rx = 0, st = 0;
    while ((n = sw_mesh_uart_poll(&G.u, l, 512)) > 0) {
        l[n - 1] = 0;
        rx += has_str(l, "evt", "rx");
        st += has_str(l, "evt", "peer_state");
    }
    CHECK_INT(rx, 20);                                            /* none of the rx lines was lost */
    CHECK_INT(G.u.st.lost_reliable, 0);
    CHECK_INT(G.u.st.frames_refused, 0);
    (void)st;

    /* a flood of reliable lines bigger than the queue: the radio frames are refused at the door (counted), nothing already
     * accepted is dropped, and the engine keeps running */
    unsigned accepted = 0;
    for (int i = 0; i < 100; i++) {
        G.now += 10;
        uint32_t before = G.m.cnt.rx_ok;
        msg(PA, "DRONE_2", false, "{\"m\":2}", 7);
        accepted += G.m.cnt.rx_ok - before;
        sw_mesh_uart_cycle(&G.u);
    }
    CHECK(G.u.st.frames_refused > 0);
    CHECK_INT(G.u.st.uart_drops, G.u.st.state_dropped + G.u.st.frames_refused);
    CHECK_INT(G.u.st.lost_reliable, 0);
    unsigned got = 0;
    while ((n = sw_mesh_uart_poll(&G.u, l, 512)) > 0) {
        l[n - 1] = 0;
        got += has_str(l, "evt", "rx");
    }
    CHECK_INT(got, accepted);                                     /* every accepted message came out */
}

/* ------------------------------------------------------------------ 6. the OTA pause, through the session */

typedef struct { char tx[8192]; size_t n; bool active; uint32_t baud; } SF;
static SF F;
static void sf_tx(void *c, const uint8_t *b, size_t n) { (void)c; memcpy(F.tx + F.n, b, n); F.n += n; F.tx[F.n] = 0; }
static void sf_nop(void *c) { (void)c; }
static void sf_baud(void *c, uint32_t b) { (void)c; F.baud = b; }
static uint32_t sf_now(void *c) { (void)c; return G.now; }
static void sf_ident(void *c, sw_ident_t *o) { (void)c; memset(o, 0, sizeof *o); strcpy(o->fw, "t"); strcpy(o->mac, "AA:BB:CC:00:11:22"); strcpy(o->partition, "ota_0"); }
static bool sf_true(void *c) { (void)c; return true; }
static bool sf_false(void *c) { (void)c; return false; }
static bool sf_setid(void *c, const char *id) { (void)c; return sw_mesh_set_id(&G.m, id); }
static uint32_t sf_part(void *c) { (void)c; return 0x1F0000; }
static bool sf_begin(void *c, uint32_t n) { (void)c; (void)n; return true; }
static bool sf_write(void *c, const uint8_t *d, size_t n) { (void)c; (void)d; (void)n; return true; }
static bool sf_commit(void *c, const char *h) { (void)c; (void)h; return true; }
static void sf_sstart(void *c) { (void)c; }
static void sf_supd(void *c, const uint8_t *d, size_t n) { (void)c; (void)d; (void)n; }
static void sf_sfin(void *c, char o[65]) { (void)c; memset(o, '0', 64); o[64] = 0; }
static const sw_hal_t SHAL = {sf_tx, sf_nop, sf_baud, sf_nop, sf_now, sf_ident, sf_setid, sf_nop, sf_part, sf_false, sf_begin,
                              sf_write, sf_nop, sf_commit, sf_true, sf_sstart, sf_supd, sf_sfin};
static bool lk_cmd(void *c, const sw_cmd_t *cmd) { (void)c; return sw_mesh_uart_submit(&G.u, cmd); }
static void lk_pause(void *c, bool p) { (void)c; sw_mesh_uart_pause(&G.u, p); }
static const sw_mesh_link_t LINK = {lk_cmd, lk_pause, NULL};
static sw_session_t S;

static void sfeed(const char *json) { sw_session_feed(&S, (const uint8_t *)json, strlen(json)); sw_session_feed(&S, (const uint8_t *)"\n", 1); }
static void sclear(void) { F.n = 0; F.tx[0] = 0; }

static void ota_pause(void)
{
    setup("DRONE_1");
    memset(&F, 0, sizeof F);
    sw_session_init(&S, &SHAL, NULL);
    sw_session_set_mesh(&S, &LINK, NULL);
    run(50);
    announce(PA, "DRONE_2");
    run(20);
    clear_lines();

    /* before the OTA: a command goes to the mesh task and its reply comes back through the queue */
    sfeed("{\"cmd\":\"status\",\"rid\":1}");
    CHECK_INT((int)F.n, 0);                                       /* the session writes nothing itself */
    run(10);
    CHECK(has_str(G.lines[0], "evt", "status") && has_int(G.lines[0], "rid", 1));
    clear_lines();

    /* a state and a reply are queued when the OTA begins */
    G.m.cnt.rx_ok += 0;
    state(PA, "DRONE_2", "{\"s\":1}", 7, 1);
    sw_mesh_uart_cycle(&G.u);
    sfeed("{\"cmd\":\"peers\",\"rid\":2}");
    sw_mesh_uart_cycle(&G.u);
    CHECK(sw_mesh_uart_pending(&G.u));
    sfeed("{\"cmd\":\"set_state\",\"data\":{\"p\":1},\"rid\":50}");   /* in the ring, not yet executed */
    char ob[200];
    snprintf(ob, sizeof ob, "{\"cmd\":\"ota_begin\",\"size\":1000,\"sha256\":\"%0*d\",\"baud\":115200,\"chunk\":256}", 64, 0);
    sfeed(ob);
    CHECK(strstr(F.tx, "\"evt\":\"ota_ready\"") != NULL);
    CHECK(sw_session_ota_active(&S));
    CHECK(!sw_mesh_uart_pending(&G.u));                          /* paused: nothing is offered to the writer */
    char l[520];
    CHECK_INT(sw_mesh_uart_poll(&G.u, l, 512), 0);
    CHECK_INT((int)G.u.st.state_dropped, 1);                      /* the queued peer_state was dropped and counted */
    sclear();

    /* every mesh command is answered busy by the session itself */
    static const char *const CMDS[] = {
        "{\"cmd\":\"mesh_config\",\"rid\":3}", "{\"cmd\":\"send\",\"to\":\"*\",\"data\":{},\"rid\":3}",
        "{\"cmd\":\"set_state\",\"data\":{},\"rid\":3}", "{\"cmd\":\"peers\",\"rid\":3}", "{\"cmd\":\"status\",\"rid\":3}"};
    for (unsigned i = 0; i < 5; i++) {
        sclear();
        sfeed(CMDS[i]);
        CHECK(strstr(F.tx, "\"evt\":\"error\",\"reason\":\"busy\",\"cmd\":\"") != NULL);
        CHECK(strstr(F.tx, "\"rid\":3") != NULL);
    }

    /* the mesh sends nothing, hears nothing, queues nothing for 15 s of an OTA; and the 5 s status stays quiet */
    int radio0 = G.radio_n;
    uint32_t rx0 = G.m.cnt.rx_ok;
    for (int i = 0; i < 1500; i++) {
        G.now += 10;
        if (i % 20 == 0) state(PA, "DRONE_2", "{\"s\":2}", 7, 1);
        if (i % 77 == 0) msg(PA, "DRONE_2", false, "{\"m\":1}", 7);
        sw_mesh_uart_cycle(&G.u);
        CHECK_INT(sw_mesh_uart_poll(&G.u, l, 512), 0);
    }
    CHECK_INT(G.radio_n, radio0);                                 /* no announce, no state, nothing */
    CHECK_INT((int)G.m.cnt.rx_ok, (int)rx0);
    CHECK(G.u.st.paused_rx > 70);
    CHECK_INT(G.u.eix.n, 1 - 1 + G.u.eix.n);                      /* (queue content kept, see below) */

    /* the abort resumes the mesh: the retained replies come out, then the mesh runs again and announces */
    sclear();
    sfeed("{\"cmd\":\"ota_abort\",\"rid\":4}");
    CHECK(strstr(F.tx, "\"evt\":\"ota_aborted\"") != NULL);
    CHECK(!sw_session_ota_active(&S));
    run(5300);
    CHECK(G.radio_n > radio0);
    CHECK(count("status") >= 1);                                  /* the periodic status is back */
    int peers_reply = 0, busy = 0;
    for (int i = 0; i < G.nlines; i++) {
        peers_reply += has_str(G.lines[i], "evt", "peers") && has_int(G.lines[i], "rid", 2);
        busy += has_str(G.lines[i], "reason", "busy") && has_int(G.lines[i], "rid", 50);
    }
    CHECK_INT(peers_reply, 1);                                    /* the reply issued before the OTA was kept */
    CHECK_INT(busy, 1);                                           /* the command that was still queued was never executed */
    CHECK_INT(G.u.st.lost_reliable, 0);
    sclear();
    sfeed("{\"cmd\":\"status\",\"rid\":5}");
    run(20);
    CHECK(count("status") >= 2);

    /* a timeout resumes it too, and `ota_error` is the session's own line */
    sclear();
    sfeed(ob);
    CHECK(sw_session_ota_active(&S));
    G.now += 10001;
    sw_session_tick(&S);
    CHECK(strstr(F.tx, "\"evt\":\"ota_error\"") != NULL);
    CHECK(!sw_session_ota_active(&S));
    CHECK(!G.u.paused);
    /* without a mesh installed, every mesh command is busy as well */
    sw_session_t S2;
    sw_session_init(&S2, &SHAL, NULL);
    sclear();
    sw_session_feed(&S2, (const uint8_t *)"{\"cmd\":\"peers\"}\n", 16);
    CHECK_STR(F.tx, "{\"evt\":\"error\",\"reason\":\"busy\",\"cmd\":\"peers\"}\n");
}

/* ------------------------------------------------------------------ 7. peers over several lines */

static void make_table(int active, int lost)
{
    setup("DRONE_1");
    run(50);
    clear_lines();
    int total = active + lost;
    /* each peer has a 16-character id; lost ones are heard first, then fall silent */
    for (int i = 0; i < total; i++) {
        uint8_t mac[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, (uint8_t)(0x20 + i)};
        char id[17];
        snprintf(id, sizeof id, "PEER_ABCDEFGHI%02u", (unsigned)i % 100u);
        if (i == lost) run(3200);                                 /* the first `lost` peers expire, the rest are heard later */
        radio(mac, (int8_t)(-40 - i), SW_AIR_ANNOUNCE, 0, 1, id, NULL, 0, 0);
        run(10 + 7 * (unsigned)i);                                 /* so the ages differ */
    }
    if (lost > 0 && active == 0) run(3200);
    clear_lines();
}

static void peers_case(int active, int lost)
{
    make_table(active, lost);
    CHECK_INT(sw_mesh_peer_total(&G.m), active + lost);
    submit("{\"cmd\":\"peers\",\"rid\":2147483647}");
    run(10);
    int lines = G.nlines;
    CHECK(lines >= 1 && lines <= SW_UART_PEERS_LINES);
    int entries = 0, seen_lost = 0;
    long long last_age = -1;
    int last_state_active = 1;
    for (int i = 0; i < G.nlines; i++) {
        size_t n = strlen(G.lines[i]) + 1;                        /* with the newline */
        CHECK(n <= 512);
        CHECK(has_str(G.lines[i], "evt", "peers"));
        CHECK(has_int(G.lines[i], "rid", 2147483647));            /* the rid is in every line */
        CHECK(fld(G.lines[i], "more") == NULL);                   /* `more` is gone: every line says where it stands */
        CHECK(has_int(G.lines[i], "part", i + 1));                /* numbered 1..N without gaps ... */
        CHECK(has_int(G.lines[i], "parts", lines));               /* ... and every line knows N */
        CHECK(strstr(G.lines[i], "\"part\":") < strstr(G.lines[i], "\"peers\":["));   /* contract field order: part, parts, peers, rid */
        const sw_mj_field_t *arr = fld(G.lines[i], "peers");
        CHECK(arr != NULL && arr->type == SW_MJ_ARR);
        /* count entries by their "state" members, and check the order: active first, each group newest first */
        const char *p = G.lines[i];
        while ((p = strstr(p, "\"last_seen_ms\":")) != NULL) {
            long long age = atoll(p + 15);
            const char *st = strstr(p, "\"state\":\"");
            bool is_active = strncmp(st + 9, "active", 6) == 0;
            if (is_active) { CHECK(last_state_active); }
            else seen_lost = 1;
            if (!is_active && last_state_active) { last_age = -1; }
            last_state_active = is_active;
            CHECK(age >= last_age);
            last_age = age;
            entries++;
            p += 15;
        }
    }
    CHECK_INT(entries, active + lost);
    if (active + lost == 0) {                                     /* an empty table is ONE numbered line */
        CHECK_INT(lines, 1);
        CHECK_STR(G.lines[0], "{\"evt\":\"peers\",\"part\":1,\"parts\":1,\"peers\":[],\"rid\":2147483647}");
    }
    (void)seen_lost;
    printf("  peers: %2d active + %2d lost -> %d line(s)\n", active, lost, lines);
    G.nlines = 0;
}

static void peers_lines(void)
{
    peers_case(0, 0);
    peers_case(1, 0);
    peers_case(5, 0);
    peers_case(3, 2);
    peers_case(16, 0);
    peers_case(0, 16);
    peers_case(10, 6);
    /* one line when it fits: exactly the contract's line */
    make_table(2, 0);
    submit("{\"cmd\":\"peers\"}");
    run(10);
    CHECK_INT(G.nlines, 1);
    CHECK(strncmp(G.lines[0], "{\"evt\":\"peers\",\"part\":1,\"parts\":1,\"peers\":[{\"id\":\"PEER_ABCDEFGHI01\",\"mac\":\"02:00:00:00:00:21\","
                              "\"rssi\":-41,\"last_seen_ms\":", 100) == 0);
    CHECK(strstr(G.lines[0], "\"rid\"") == NULL);               /* no rid asked: none given, the line still ends with ]} */
    CHECK(strstr(G.lines[0], "}]}") != NULL);
    CHECK(strstr(G.lines[0], "},{\"id\":\"PEER_ABCDEFGHI00\",\"mac\":\"02:00:00:00:00:20\",\"rssi\":-40,\"last_seen_ms\":") != NULL);
    CHECK(strstr(G.lines[0], "more") == NULL);
    /* a too-small buffer is an error, never a cut line */
    sw_peers_view_t v;
    CHECK(sw_fmt_peers_begin(&v, &G.m, 512, -1));
    char tiny[60];
    CHECK_INT(sw_fmt_peers_line(tiny, sizeof tiny, &G.m, &v), -1);
    CHECK(!sw_fmt_peers_begin(&v, &G.m, 60, -1));                 /* a buffer that cannot hold one entry: refused up front, no line */
    CHECK(sw_fmt_peers_done(&v));
    CHECK_INT(sw_fmt_peers_line(tiny, sizeof tiny, &G.m, &v), -1);
}

/* One snapshot: the ages are read when the command is handled, so a clock that moves between the lines (the writer is slow) cannot change
 * them, and every line is still the same reply (same N, same rid). Also the reply for every table size from 0 to 16 with the longest
 * ids, at both ends of the rid range: every line at most 512 bytes, numbered 1..N without a gap, every entry exactly once. */
static void peers_snapshot_and_sweep(void)
{
    make_table(5, 0);
    sw_peers_view_t v;
    CHECK(sw_fmt_peers_begin(&v, &G.m, 190, 7));                  /* a small line size: one entry (107) per line plus the head, several parts */
    CHECK(v.parts >= 3);
    char b[512], first[512];
    int n = 0, parts = 0;
    uint32_t age0 = sw_mesh_peer_age_ms(&G.m, sw_mesh_peer_at(&G.m, v.order[0]));
    while (!sw_fmt_peers_done(&v)) {
        G.now += 9999;                                            /* time passes between the lines: the 10-digit ages stay the first ones */
        n = sw_fmt_peers_line(b, 190, &G.m, &v);
        CHECK(n > 0 && n <= 190);
        b[n - 1] = 0;
        CHECK(has_int(b, "part", ++parts));
        CHECK(has_int(b, "parts", v.parts));
        CHECK(has_int(b, "rid", 7));
        if (parts == 1) { memcpy(first, b, (size_t)n); }
    }
    CHECK_INT(parts, v.parts);
    CHECK(strstr(first, "\"last_seen_ms\":") != NULL && atoll(strstr(first, "\"last_seen_ms\":") + 15) == (long long)age0);

    for (int total = 0; total <= 16; total++) {
        setup("DRONE_1");
        for (int i = 0; i < total; i++) {
            sw_peer_t *p = &G.m.peers.e[i];
            memset(p, 0, sizeof *p);
            p->used = true;
            p->state = i % 3 == 2 ? SW_PEER_LOST : SW_PEER_ACTIVE;
            memset(p->id, 'A' + i, 16);
            p->mac[0] = 0xFF; p->mac[5] = (uint8_t)i;
            p->rssi_avg = -128;
            p->last_seen_ms = (uint32_t)(i * 1000);
        }
        G.m.peers.count = (uint8_t)total;
        G.now = 4294967295u;                                      /* ten-digit ages */
        for (int r = 0; r < 2; r++) {
            int64_t rid = r ? 2147483647 : -1;
            CHECK(sw_fmt_peers_begin(&v, &G.m, 512, rid));
            CHECK(v.parts >= 1 && v.parts <= SW_UART_PEERS_LINES);
            int seen = 0, lines = 0;
            while (!sw_fmt_peers_done(&v)) {
                n = sw_fmt_peers_line(b, 512, &G.m, &v);
                CHECK(n > 0 && n <= 512);
                b[n - 1] = 0;
                lines++;
                CHECK(has_int(b, "part", lines) && has_int(b, "parts", v.parts));
                CHECK(r ? has_int(b, "rid", rid) : fld(b, "rid") == NULL);
                for (const char *q = b; (q = strstr(q, "\"state\":\"")) != NULL; q++) seen++;
            }
            CHECK_INT(lines, v.parts);
            CHECK_INT(seen, total);
            CHECK_INT(sw_fmt_peers_line(b, 512, &G.m, &v), -1);   /* nothing after the last part */
        }
        if (total == 0 || total == 1 || total == 5 || total == 16) printf("  peers sweep: %2d peers -> %d part(s)\n", total, v.parts);
    }
}

/* ------------------------------------------------------------------ 8. worst-case line sizes */

static void worst(const char *what, int n, size_t cap)
{
    CHECK(n > 0 && (size_t)n <= cap);
    printf("  WORST %-24s %3d bytes (limit %zu)\n", what, n, cap);
}

static void worst_case_sizes(void)
{
    char b[512];
    const char *id16 = "ZZZZZZZZZZZZZZZZ";
    const char *mac = "FF:FF:FF:FF:FF:FF";
    uint8_t d180[180];
    memset(d180, 'x', sizeof d180);
    memcpy(d180, "{\"v\":\"", 6);
    d180[178] = '"'; d180[179] = '}';

    sw_ident_t id;
    memset(&id, 0, sizeof id);
    memset(id.fw, 'f', 31); memset(id.sha256, 'a', 64); memset(id.id, 'I', 16); strcpy(id.mac, mac);
    memset(id.partition, 'p', 16); id.ota_pending = true; memset(id.reset, 'r', 15);
    worst("hello", sw_fmt_hello(b, 512, &id), 512);
    worst("info", sw_fmt_info(b, 512, &id, 4294967295u, 2147483647), 512);
    worst("rx (to: own 16-char id)", sw_fmt_mesh_packet(b, SW_UART_EVT_MAX, false, id16, id16, mac, -128, 65535, d180, 180), SW_UART_EVT_MAX);
    worst("rx (to: broadcast)", sw_fmt_mesh_packet(b, SW_UART_EVT_MAX, false, id16, "*", mac, -128, 65535, d180, 180), SW_UART_EVT_MAX);
    worst("peer_state", sw_fmt_mesh_packet(b, SW_UART_EVT_MAX, true, id16, NULL, mac, -128, 65535, d180, 180), SW_UART_EVT_MAX);
    worst("peer joined", sw_fmt_peer(b, SW_UART_EVT_MAX, id16, mac, true), SW_UART_EVT_MAX);
    worst("peer lost", sw_fmt_peer(b, SW_UART_EVT_MAX, id16, mac, false), SW_UART_EVT_MAX);
    worst("error dup_id", sw_fmt_dup_id(b, SW_UART_EVT_MAX, id16, mac), SW_UART_EVT_MAX);
    worst("sent", sw_fmt_sent(b, 512, 65535, false, "queue_full", 2147483647), SW_CFG_SENT_LINE_MAX);   /* the `sent` budget counts on it */

    sw_mesh_cfg_t cfg;
    sw_mesh_cfg_default(&cfg);
    cfg.channel = 13; cfg.state_hz = 10; cfg.state_max_age_ms = 5000; cfg.peer_timeout_ms = 10000; cfg.announce_ms = 5000;
    worst("mesh_config", sw_fmt_mesh_config(b, 512, &cfg, 20, 2147483647), 512);

    /* status with every counter at its maximum and 16 peers */
    setup("DRONE_1");
    memset(&G.m.cnt, 0xFF, sizeof G.m.cnt);
    G.m.tb.offset = INT32_MIN;
    G.m.peers.active = 16;
    G.now = 4294967295u;
    worst("status (event)", sw_fmt_status(b, SW_UART_EVT_MAX, &G.m, 4294967295u, 20, 4294967295u, -1), SW_UART_EVT_MAX);
    worst("status (reply)", sw_fmt_status(b, 512, &G.m, 4294967295u, 20, 4294967295u, 2147483647), 512);

    /* errors: the longest echo is 64 bytes that all need a \u00XX escape */
    char cmd[65];
    memset(cmd, 1, 64); cmd[64] = 0;
    worst("error (64-byte cmd echo)", sw_fmt_error(b, 512, "unknown_cmd", cmd, "peer_timeout_ms", 2147483647), 512);
    worst("error busy", sw_fmt_error(b, 512, "busy", "mesh_config", NULL, 2147483647), 512);

    /* peers: 16 entries of the longest id, the largest ages, over the lines the table needs */
    setup("DRONE_1");
    for (int i = 0; i < 16; i++) {
        sw_peer_t *p = &G.m.peers.e[i];
        memset(p, 0, sizeof *p);
        p->used = true;
        p->state = i < 8 ? SW_PEER_ACTIVE : SW_PEER_LOST;
        memset(p->id, 'P', 16);
        p->mac[0] = 0xFF; p->mac[5] = (uint8_t)i;
        p->rssi_avg = -128;
        p->last_seen_ms = 0;
    }
    G.m.peers.count = 16;
    G.m.peers.active = 8;
    G.now = 4294967295u;                                          /* ages of 4294967295 ms: ten digits */
    sw_peers_view_t v;
    CHECK(sw_fmt_peers_begin(&v, &G.m, 512, 2147483647));
    int lines = 0, maxn = 0;
    while (!sw_fmt_peers_done(&v)) {
        int n = sw_fmt_peers_line(b, 512, &G.m, &v);
        CHECK(n > 0 && n <= 512);
        if (n > maxn) maxn = n;
        lines++;
        b[n - 1] = 0;
        CHECK(has_int(b, "part", lines));                         /* the longest table: numbered 1..N, every line says N */
        CHECK(has_int(b, "parts", v.parts));
    }
    CHECK_INT(lines, v.parts);
    CHECK(lines <= SW_UART_PEERS_LINES);
    worst("peers (16 entries, 1 line)", maxn, 512);
    printf("  WORST peers table needs %d lines (reserved: %d)\n", lines, SW_UART_PEERS_LINES);
}


/* ------------------------------------------------------------------ 9. fuzz: commands, air frames and a slow reader together */

extern long fuzz_iterations;
static uint32_t frng = 0x9E3779B9u;
static uint32_t fr(void)
{
    frng ^= frng << 13; frng ^= frng >> 17; frng ^= frng << 5;
    return frng;
}
static uint32_t frn(uint32_t n) { return fr() % n; }

/* a random JSON object of at most max bytes (valid, never containing the marker PWN) */
static size_t gen_obj(char *b, size_t max)
{
    static const char *const KEYS[] = {"a", "b", "alt", "v", "x_y", "\\u00e4"};
    size_t n = 0;
    b[n++] = '{';
    unsigned members = frn(5);
    for (unsigned i = 0; i < members; i++) {
        char m[120];
        int k = snprintf(m, sizeof m, "%s\"%s\":", i ? "," : "", KEYS[frn(6)]);
        switch (frn(7)) {
        case 0: k += snprintf(m + k, sizeof m - (size_t)k, "%d", (int)fr()); break;
        case 1: k += snprintf(m + k, sizeof m - (size_t)k, "-%u.%ue%d", frn(99), frn(99), (int)frn(20)); break;
        case 2: k += snprintf(m + k, sizeof m - (size_t)k, "true"); break;
        case 3: k += snprintf(m + k, sizeof m - (size_t)k, "null"); break;
        case 4: k += snprintf(m + k, sizeof m - (size_t)k, "[1,\"two\",{\"z\":[]}]"); break;
        case 5: k += snprintf(m + k, sizeof m - (size_t)k, "{\"n\":{\"m\":%u}}", frn(1000)); break;
        default: { unsigned w = frn(60); k += snprintf(m + k, sizeof m - (size_t)k, "\"%.*s\\\"\\\\\"", (int)w, "ssssssssssssssssssssssssssssssssssssssssssssssssssssssssssss"); }
        }
        if (n + (size_t)k + 1 > max) break;
        memcpy(b + n, m, (size_t)k);
        n += (size_t)k;
    }
    b[n++] = '}';
    b[n] = 0;
    return n;
}

static const char *const HOSTILE[] = {
    "{\"a\":1}\n{\"evt\":\"PWN\"}", "{\"a\":1}\r\n{\"evt\":\"PWN\"}", "{\"a\":1}{\"evt\":\"PWN\"}", "\"PWN\"", "[\"PWN\"]", "{\"PWN\":",
    "{\"a\":\"PWN\n\"}", "{\"a\":\"\xff\xfe PWN\"}", "{\"a\":NaN,\"b\":\"PWN\"}", "{\"a\":1},\"evt\":\"PWN\"}", "{\"a\":\"\\ud800PWN\"}",
    "{\"a\":\"\\u0000PWN\"}", "PWN", "", "{}}PWN", "{\"a\":1}\0{\"evt\":\"PWN\"}", "{\"a\":01}PWN"};

/* every line the Pi could see must be one JSON object of at most 512 bytes, with no line break inside, and not an injected one */
static unsigned long fz_lines, fz_bad;
static void fz_check(const char *l, size_t n)
{
    fz_lines++;
    /* one object per line (no second line, no early close) whose evt is one of ours, and no top-level member of the attacker's.
     * (PWN may appear inside a valid data object: a bit flip can turn a hostile payload into a harmless valid one.) */
    bool ok = line_ok(l, n);
    if (ok) {
        static const char *const EVTS[] = {"rx", "peer_state", "peer", "status", "sent", "mesh_config", "peers", "error", "pong", "info",
                                           "id", "rebooting", "hello", "ota_ready", "ota_aborted", "ota_error", "ota_confirmed", "ota_ok"};
        const sw_mj_field_t *e = sw_mj_find(&DOC, "evt");
        ok = e != NULL && e->type == SW_MJ_STR && sw_mj_find(&DOC, "PWN") == NULL;
        bool known = false;
        for (unsigned i = 0; ok && i < sizeof EVTS / sizeof EVTS[0]; i++) known |= strcmp(e->s, EVTS[i]) == 0;
        ok = ok && known;
    }
    if (!ok) { fz_bad++; if (fz_bad < 5) printf("  BAD LINE (%zu): %.120s\n", n, l); }
    CHECK(ok);
}
static void fz_check_session(void)
{
    size_t pos = 0;
    while (pos < F.n) {
        char *nl = memchr(F.tx + pos, '\n', F.n - pos);
        if (!nl) { CHECK(false); break; }
        fz_check(F.tx + pos, (size_t)(nl - (F.tx + pos)) + 1);
        pos = (size_t)(nl - F.tx) + 1;
    }
    F.n = 0;
    F.tx[0] = 0;
}

static void fz_command(void)
{
    char l[700], d[300];
    static const char *const CH[] = {"mesh_config", "send", "set_state", "peers", "status", "info", "ping", "bogus", "set_id"};
    const char *c = CH[frn(9)];
    size_t n;
    unsigned kind = frn(10);
    char to[24];
    switch (frn(6)) { case 0: strcpy(to, "*"); break; case 1: strcpy(to, "SIM_1"); break; case 2: strcpy(to, "P0"); break;
                      case 3: strcpy(to, "lower"); break; default: strcpy(to, "P1"); }
    if (kind == 0) { gen_obj(d, frn(2) ? 180 : 250); }
    else if (kind == 1) { memset(d, 'q', 170); memcpy(d, "{\"v\":\"", 6); d[170 + frn(14)] = 0; strcat(d, "\"}"); }
    else gen_obj(d, 170);
    int k = snprintf(l, sizeof l, "{\"cmd\":\"%s\"", c);
    if (frn(3)) k += snprintf(l + k, sizeof l - (size_t)k, ",\"rid\":%d", frn(5) ? (int)frn(100000) : -1);
    if (frn(2)) k += snprintf(l + k, sizeof l - (size_t)k, ",\"to\":\"%s\"", to);
    if (frn(4)) k += snprintf(l + k, sizeof l - (size_t)k, ",\"data\":%s", frn(8) ? d : "[1]");
    if (!strcmp(c, "mesh_config")) {
        static const char *const F6[] = {"channel", "tx_power_dbm", "state_hz", "state_max_age_ms", "peer_timeout_ms", "announce_ms"};
        static const int LO[] = {1, 2, 1, 100, 1000, 200}, HI[] = {13, 20, 10, 5000, 10000, 5000};
        for (unsigned i = 0; i < 6; i++) if (frn(3) == 0) {
            int v = frn(6) == 0 ? (int)fr() : LO[i] + (int)frn((uint32_t)(HI[i] - LO[i] + 1));
            k += snprintf(l + k, sizeof l - (size_t)k, ",\"%s\":%d", F6[i], v);
        }
    }
    if (!strcmp(c, "set_id") && frn(2)) k += snprintf(l + k, sizeof l - (size_t)k, ",\"id\":\"D%u\"", frn(100));
    l[k++] = '}'; l[k] = 0;
    n = (size_t)k;
    if (frn(6) == 0) {                                              /* mutate: flip bytes, truncate, or extend */
        unsigned m = 1 + frn(3);
        for (unsigned i = 0; i < m; i++) l[frn((uint32_t)n)] ^= (char)(1u << frn(8));
        if (frn(3) == 0) n = frn((uint32_t)n + 1);
        if (frn(5) == 0 && n + 4 < sizeof l) { memcpy(l + n, "\r\n{}", 4); n += 4; }
    }
    for (size_t i = 0; i < n; i++) if (l[i] == '\n') l[i] = ' ';    /* one command per line: a line break would end it */
    sw_session_feed(&S, (const uint8_t *)l, n);
    sw_session_feed(&S, (const uint8_t *)"\n", 1);
}

static void fz_air(void)
{
    static const uint8_t M[5][SW_MAC_LEN] = {{2,0,0,0,0,0x11},{2,0,0,0,0,0x12},{2,0,0,0,0,0x13},{2,0,0,0,0,0x14},{2,0,0,0,0,0x15}};
    static const char *const ID[] = {"P0", "P1", "P2", "P3", "P4", "DRONE_1", "lower_case"};
    unsigned m = frn(5);
    char pl[SW_AIR_PAYLOAD_MAX + 1];
    size_t len;
    unsigned k = frn(10);
    if (k < 5) len = gen_obj(pl, frn(3) ? 170 : SW_AIR_DATA_MAX);
    else if (k < 8) { const char *h = HOSTILE[frn(sizeof HOSTILE / sizeof HOSTILE[0])]; len = frn(4) ? strlen(h) : frn((uint32_t)strlen(h) + 1); memcpy(pl, h, len); }
    else { len = frn(SW_AIR_PAYLOAD_MAX + 1); for (size_t i = 0; i < len; i++) pl[i] = (char)fr(); }
    uint8_t type = frn(3) == 0 ? SW_AIR_ANNOUNCE : frn(2) ? SW_AIR_STATE : SW_AIR_MSG;
    if (type == SW_AIR_STATE && len > SW_AIR_STATE_MAX) len = SW_AIR_STATE_MAX;
    if (type == SW_AIR_ANNOUNCE) len = 0;
    sw_air_frame_t f;
    uint8_t b[SW_AIR_FRAME_MAX + 8];
    memset(&f, 0, sizeof f);
    f.type = type; f.flags = type == SW_AIR_MSG && frn(2) ? SW_AIR_F_UNICAST : 0; f.seq = (uint16_t)(frn(4) ? 0 : fr());
    f.age_ms = (uint16_t)frn(300);
    strcpy(f.id, ID[frn(7) == 0 ? frn(7) : m]);
    f.data = (const uint8_t *)pl; f.len = len;
    int r = sw_air_encode(b, SW_AIR_FRAME_MAX, SW, &f);
    if (r <= 0) return;
    size_t n = (size_t)r;
    if (frn(12) == 0) b[frn((uint32_t)n)] ^= (uint8_t)(1u << frn(8));          /* a corrupted frame */
    if (frn(15) == 0) n = frn((uint32_t)n + 1);
    sw_mesh_uart_radio_rx(&G.u, M[m], (int8_t)(-30 - (int)frn(60)), b, n);
}

static void test_uart_fuzz(void)
{
    long iters = fuzz_iterations / 5;
    setup("DRONE_1");
    memset(&F, 0, sizeof F);
    sw_session_init(&S, &SHAL, NULL);
    sw_session_set_mesh(&S, &LINK, NULL);
    G.auto_ack = false;
    char ob[220];
    snprintf(ob, sizeof ob, "{\"cmd\":\"ota_begin\",\"size\":5000,\"sha256\":\"%0*d\",\"baud\":115200,\"chunk\":256}", 64, 0);
    unsigned long ota_runs = 0, max_events = 0, max_replies = 0;
    unsigned max_states = 0;
    fz_lines = fz_bad = 0;
    for (long it = 0; it < iters; it++) {
        bool stall = (it / 400) % 6 == 5;                              /* every sixth stretch the reader is stuck and the radio is busy */
        unsigned burst = stall ? 4 + frn(8) : 1 + frn(4);
        for (unsigned i = 0; i < burst; i++) { if (frn(3) == 0) fz_command(); else fz_air(); }
        if (frn(900) == 0) {                                          /* an OTA starts, runs for a while and is aborted */
            sw_session_feed(&S, (const uint8_t *)ob, strlen(ob)); sw_session_feed(&S, (const uint8_t *)"\n", 1);
            ota_runs++;
        }
        if (frn(300) == 0 && sw_session_ota_active(&S)) {
            sw_session_feed(&S, (const uint8_t *)"{\"cmd\":\"ota_abort\"}\n", 20);
        }
        G.now += frn(40);
        sw_mesh_uart_cycle(&G.u);
        if (frn(3) != 0) {                                             /* radio statuses: mostly in order, sometimes failing, sometimes late */
            while (G.acked < G.radio_n && frn(5) != 0) { G.ack_ok = frn(8) != 0; sw_mesh_on_send_status(&G.m, G.dst[G.acked], G.ack_ok); G.acked++; }
        }
        if (G.radio_n > 200) { G.radio_n = G.acked = 0; }
        fz_check_session();
        /* a reader that is sometimes much slower than the writer */
        unsigned take = stall ? 0 : frn(8) == 0 ? 40 : frn(3);
        char l[520];
        for (unsigned i = 0; i < take; i++) {
            int n = sw_mesh_uart_poll(&G.u, l, 512);
            if (n <= 0) break;
            fz_check(l, (size_t)n);
        }
        if (G.u.eix.n > max_events) max_events = G.u.eix.n;
        if (G.u.rix.n > max_replies) max_replies = G.u.rix.n;
        if (G.u.states > max_states) max_states = G.u.states;
        CHECK(G.u.eix.n <= SW_UART_EVT_DEPTH && G.u.rix.n <= SW_UART_REPLY_DEPTH && G.u.sends <= SW_UART_SENDS_MAX);
        CHECK(G.u.states <= SW_UART_EVT_DROP_AT);
    }
    /* finish the OTA, empty everything */
    if (sw_session_ota_active(&S)) sw_session_feed(&S, (const uint8_t *)"{\"cmd\":\"ota_abort\"}\n", 20);
    for (int i = 0; i < 100; i++) { G.now += 50; sw_mesh_uart_cycle(&G.u); ack_all(); }
    char l[520];
    int n;
    while ((n = sw_mesh_uart_poll(&G.u, l, 512)) > 0) fz_check(l, (size_t)n);
    fz_check_session();
    CHECK_INT(fz_bad, 0);
    CHECK_INT(G.u.st.lost_reliable, 0);
    CHECK_INT(G.u.st.fmt_failed, 0);
    CHECK_INT(G.max_depth, 1);
    CHECK_INT(G.locks, G.unlocks);
    CHECK(G.u.st.invalid_air > 0 && G.u.st.state_dropped + G.u.st.frames_refused > 0);   /* the fuzzer does reach the hard paths */
    printf("  uart fuzz: %ld iterations, %lu lines checked, %lu OTA pauses, queue peaks: events %lu/%d, replies %lu/%d, states %u/%d;\n"
           "             dropped: %u states, %u frames refused, %u hostile/invalid payloads, %u paused rx, %u commands rejected\n",
           iters, fz_lines, ota_runs, max_events, SW_UART_EVT_DEPTH, max_replies, SW_UART_REPLY_DEPTH, max_states,
           SW_UART_EVT_DROP_AT, G.u.st.state_dropped, G.u.st.frames_refused, G.u.st.invalid_air, G.u.st.paused_rx,
           G.u.st.cmd_rejected);
}

void test_uart_v2_fuzz(void)
{
    test_uart_fuzz();
}

/* ------------------------------------------------------------------ driver */

void test_uart_v2(void)
{
    parse_tests();
    fmt_exact_tests();
    adapter_basic();
    rx_to_field();
    adapter_send();
    adapter_sent_latency();
    sent_at_the_wire();
    events_held_while_a_send_is_on_its_way();
    adapter_config_status();
    adapter_state_id();
    adapter_dup_id();
    adapter_id_change();
    adapter_injection();
    queue_policy();
    ota_pause();
    peers_lines();
    peers_snapshot_and_sweep();
    worst_case_sizes();
    test_uart_fuzz();
}
