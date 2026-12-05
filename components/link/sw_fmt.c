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
    jw_key(w, "proto"); jw_i64(w, 2);
    jw_key(w, "caps"); jw_raw(w, id->mesh ? "[\"ota\",\"mesh\"]" : "[\"ota\"]");   /* contract 3: "mesh" only if the mesh is really up */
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


void sw_fmt_mac(char out[18], const uint8_t mac[SW_MAC_LEN])
{
    static const char hex[] = "0123456789ABCDEF";
    for (unsigned i = 0; i < SW_MAC_LEN; i++) {
        out[3 * i] = hex[mac[i] >> 4];
        out[3 * i + 1] = hex[mac[i] & 15];
        out[3 * i + 2] = i == SW_MAC_LEN - 1 ? '\0' : ':';
    }
}

static void jw_knum(jw_t *w, const char *name, int64_t value)
{
    jw_key(w, name);
    jw_i64(w, value);
}

int sw_fmt_mesh_config(char *buf, size_t cap, const sw_mesh_cfg_t *cfg, int power_dbm, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "mesh_config");
    jw_knum(&w, "channel", cfg->channel);
    jw_knum(&w, "tx_power_dbm", power_dbm);
    jw_knum(&w, "state_hz", cfg->state_hz);
    jw_knum(&w, "state_max_age_ms", cfg->state_max_age_ms);
    jw_knum(&w, "peer_timeout_ms", cfg->peer_timeout_ms);
    jw_knum(&w, "announce_ms", cfg->announce_ms);
    jw_rid(&w, rid);
    return jw_end(&w);
}

int sw_fmt_sent(char *buf, size_t cap, uint16_t seq, bool ok, const char *reason, int64_t rid)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "sent");
    jw_knum(&w, "seq", seq);
    jw_key(&w, "ok"); jw_raw(&w, ok ? "true" : "false");
    jw_key(&w, "reason");
    if (reason == NULL) jw_raw(&w, "null"); else jw_str(&w, reason, 0);
    jw_rid(&w, rid);
    return jw_end(&w);
}

int sw_fmt_mesh_packet(char *buf, size_t cap, bool state, const char *id, const char *to, const char *mac, int rssi,
                       uint16_t seq_or_age, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (data[i] == '\n' || data[i] == '\r' || data[i] == 0) return -1;   /* never embed a line break or a NUL */
    }
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, state ? "peer_state" : "rx");
    jw_key(&w, "from"); jw_str(&w, id, 0);
    if (!state) {                                   /* rx only (contract 8.2): evt, from, to, mac, rssi, seq, data */
        jw_key(&w, "to"); jw_str(&w, to, 0);
    }
    jw_key(&w, "mac"); jw_str(&w, mac, 0);
    jw_knum(&w, "rssi", rssi);
    jw_knum(&w, state ? "age_ms" : "seq", seq_or_age);
    jw_key(&w, "data");
    for (size_t i = 0; i < len; i++) jw_ch(&w, (char)data[i]);
    return jw_end(&w);
}

int sw_fmt_peer(char *buf, size_t cap, const char *id, const char *mac, bool joined)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "peer");
    jw_key(&w, "from"); jw_str(&w, id, 0);
    jw_key(&w, "mac"); jw_str(&w, mac, 0);
    jw_key(&w, "state"); jw_str(&w, joined ? "joined" : "lost", 0);
    return jw_end(&w);
}

int sw_fmt_dup_id(char *buf, size_t cap, const char *id, const char *mac)
{
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "error");
    jw_key(&w, "reason"); jw_str(&w, "dup_id", 0);
    jw_key(&w, "id"); jw_str(&w, id, 0);
    jw_key(&w, "mac"); jw_str(&w, mac, 0);
    return jw_end(&w);
}

/* ---- `peers` reply (contract 8.1, 8.1a). One snapshot of the table, written as numbered parts:
 *     {"evt":"peers","part":P,"parts":N,"peers":[...],"rid":R}      P = 1..N, on EVERY line, also when N = 1
 * so the Pi can tell a lost line (a gap) from a short table. An empty table is one line, part 1 of 1, "peers":[].
 * The table has up to 16 entries of at most 107 bytes and a line holds 512 bytes at most, so sw_fmt_peers_begin() takes the snapshot
 * (the order, and every age: the ages are read ONCE, so the lines of one reply agree) and plans the cuts: how many entries each line
 * gets, filled greedily, and with that N, which every line has to carry and which therefore must be known before the first
 * line is written. sw_fmt_peers_line() then only writes what the plan says, so a line can neither overflow nor disagree with N.
 * Active peers come first, then lost ones, each group most recently heard first. */

static unsigned digits(int64_t v)
{
    unsigned n = 1;
    for (; v >= 10; v /= 10) n++;
    return n;
}

static void jw_bytes(jw_t *w, const char *s, size_t n)
{
    if (w->ovf || w->len + n > w->cap) {
        w->ovf = true;
        return;
    }
    memcpy(w->buf + w->len, s, n);
    w->len += n;
}

/* one table entry, as the line shows it; `age` is the snapshot value. -1 if tmp is too small (cannot happen: at most 107 bytes) */
static int peer_entry(char *tmp, size_t cap, const sw_peer_t *p, uint32_t age)
{
    char mac[18]; sw_fmt_mac(mac, p->mac);
    jw_t e; jw_init(&e, tmp, cap);
    jw_raw(&e, "{\"id\":"); jw_str(&e, p->id, 0);
    jw_key(&e, "mac"); jw_str(&e, mac, 0);
    jw_knum(&e, "rssi", p->rssi_avg);
    jw_knum(&e, "last_seen_ms", age);
    jw_key(&e, "state"); jw_str(&e, p->state == SW_PEER_ACTIVE ? "active" : "lost", 0);
    jw_ch(&e, '}');
    return e.ovf ? -1 : (int)e.len;
}

bool sw_fmt_peers_begin(sw_peers_view_t *v, const sw_mesh_t *mesh, size_t cap, int64_t rid)
{
    unsigned total = sw_mesh_peer_total(mesh);
    memset(v, 0, sizeof *v);
    v->rid = rid;
    for (unsigned i = 0; i < total && i < SW_PEERS_MAX; i++) {
        const sw_peer_t *p = sw_mesh_peer_at(mesh, i);
        if (p == NULL) continue;
        uint32_t a = sw_mesh_peer_age_ms(mesh, p);
        unsigned at = v->n++;
        /* insertion sort: active before lost, then the smallest age (most recently heard) first */
        while (at > 0) {
            const sw_peer_t *q = sw_mesh_peer_at(mesh, v->order[at - 1]);
            bool before = (p->state == SW_PEER_ACTIVE && q->state != SW_PEER_ACTIVE) ||
                          (p->state == q->state && a < v->age[at - 1]);
            if (!before) break;
            v->order[at] = v->order[at - 1];
            v->age[at] = v->age[at - 1];
            at--;
        }
        v->order[at] = (uint8_t)i;
        v->age[at] = a;
    }
    /* what every line carries besides its entries: {"evt":"peers","part":P,"parts":N,"peers":[ ... ]  ,"rid":R}\n. P and N are planned
     * with two digits each (N <= 16), so the real lines are never longer than the plan. */
    size_t base = strlen("{\"evt\":\"peers\",\"part\":00,\"parts\":00,\"peers\":[") + 1 + 2 +
                  (rid >= 0 ? strlen(",\"rid\":") + digits(rid) : 0);
    size_t used = 0;
    unsigned in_part = 0, part = 0;
    for (unsigned i = 0; i < v->n; i++) {
        char tmp[128];
        int len = peer_entry(tmp, sizeof tmp, sw_mesh_peer_at(mesh, v->order[i]), v->age[i]);
        if (len < 0) return false;
        size_t need = (size_t)len + (in_part != 0 ? 1u : 0u);
        if (base + used + need > cap) {
            if (in_part == 0) return false;               /* not even one entry fits: the caller's buffer is too small */
            part++;                                       /* close this part, start the next one with this entry */
            v->cut[part] = (uint8_t)i;
            used = 0;
            in_part = 0;
            need = (size_t)len;
            if (base + need > cap) return false;
        }
        used += need;
        in_part++;
    }
    v->parts = (uint8_t)(part + 1);                       /* an empty table is one part with no entries */
    v->cut[v->parts] = v->n;
    return true;
}

bool sw_fmt_peers_done(const sw_peers_view_t *v)
{
    return v->parts == 0 || v->part >= v->parts;
}

int sw_fmt_peers_line(char *buf, size_t cap, const sw_mesh_t *mesh, sw_peers_view_t *v)
{
    if (sw_fmt_peers_done(v)) return -1;
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "peers");
    jw_knum(&w, "part", v->part + 1);
    jw_knum(&w, "parts", v->parts);
    jw_key(&w, "peers"); jw_ch(&w, '[');
    for (unsigned i = v->cut[v->part]; i < v->cut[v->part + 1]; i++) {
        char tmp[128];
        int len = peer_entry(tmp, sizeof tmp, sw_mesh_peer_at(mesh, v->order[i]), v->age[i]);
        if (len < 0) return -1;
        if (i != v->cut[v->part]) jw_ch(&w, ',');
        jw_bytes(&w, tmp, (size_t)len);
    }
    jw_ch(&w, ']');
    jw_rid(&w, v->rid);
    int n = jw_end(&w);
    if (n > 0) v->part++;
    return n;
}

int sw_fmt_status(char *buf, size_t cap, const sw_mesh_t *mesh, uint32_t uart_drops,
                   int power_dbm, uint32_t uptime_ms, int64_t rid)
{
    const sw_mesh_counters_t *c = sw_mesh_counters(mesh);
    jw_t w; jw_init(&w, buf, cap);
    jw_start(&w, "status");
    jw_knum(&w, "peers", sw_mesh_peer_active_count(mesh));
    jw_knum(&w, "tx_ok", (uint64_t)c->tx_status_uni_ok + c->tx_status_bcast_ok);
    jw_knum(&w, "tx_fail", (uint64_t)c->tx_status_uni_fail + c->tx_status_bcast_fail + c->tx_radio_fail + c->tx_status_timeout);
    jw_knum(&w, "rx", c->rx_ok);
    jw_knum(&w, "uart_drops", uart_drops);
    jw_knum(&w, "state_stale", c->state_stale_skips);
    jw_knum(&w, "channel", sw_mesh_config(mesh)->channel);
    jw_knum(&w, "tx_power_dbm", power_dbm);
    jw_knum(&w, "uptime_ms", uptime_ms);
    jw_knum(&w, "time_offset_ms", sw_mesh_time_offset_ms(mesh));
    jw_rid(&w, rid);
    return jw_end(&w);
}
