#include "mesh_dbg.h"

#if defined(SW_MESHTEST) && SW_MESHTEST

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/message_buffer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sw_mj.h"

#define LINE_MAX_LEN   2048           /* one dbg line; dbg_status is about 1 KB with two peers */
#define MB_BYTES       6144           /* UART writer queue: ~6 status lines of slack at 115200 */
#define WRITER_STACK   2048
#define WRITER_PRIO    3              /* below the mesh task: a slow UART never delays tick() */
#define STATUS_MS      1000
#define HOLD_MS        100            /* dbg_state keeps the state fresh so it is broadcast at the configured rate */
#define IN_MAX         256            /* longest accepted test command line */

/* ------------------------------------------------------------------ output: message buffer -> writer task -> UART0 */

static StaticMessageBuffer_t s_mbs;
static uint8_t               s_mb_mem[MB_BYTES + 1];
static MessageBufferHandle_t s_mb;
static StaticSemaphore_t     s_push_mtx_buf;
static SemaphoreHandle_t     s_push_mtx;
static StaticTask_t          s_wtcb;
static StackType_t           s_wstack[WRITER_STACK];
static TaskHandle_t          s_wtask;
static uint32_t              s_out_drops;

static void writer_task(void *arg)
{
    (void)arg;
    static char line[LINE_MAX_LEN];
    for (;;) {
        size_t n = xMessageBufferReceive(s_mb, line, sizeof line, portMAX_DELAY);
        if (n > 0) {
            uart_write_bytes(UART_NUM_0, line, n);    /* one call per line: the driver's TX mutex keeps lines whole */
        }
    }
}

/* callers: the mesh task (events, status) and the link task (command acks) */
static void emit(const char *line, size_t n)
{
    if (s_mb == NULL || n == 0) {
        return;
    }
    xSemaphoreTake(s_push_mtx, portMAX_DELAY);
    if (xMessageBufferSend(s_mb, line, n, 0) != n) {
        s_out_drops++;
    }
    xSemaphoreGive(s_push_mtx);
}

/* ------------------------------------------------------------------ bounded JSON builder */

typedef struct {
    char  *b;
    size_t cap, n;
    bool   ovf;
} jb_t;

static void jf(jb_t *j, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void jf(jb_t *j, const char *fmt, ...)
{
    if (j->ovf) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    int r = vsnprintf(j->b + j->n, j->cap - j->n, fmt, ap);
    va_end(ap);
    if (r < 0 || (size_t)r >= j->cap - j->n) {
        j->ovf = true;
        return;
    }
    j->n += (size_t)r;
}

static void mac_str(char out[18], const uint8_t m[SW_MAC_LEN])
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ------------------------------------------------------------------ per-peer receive statistics the engine does not keep */

typedef struct {
    bool     used;
    uint8_t  mac[SW_MAC_LEN];
    uint32_t state_rx, msg_uni, msg_bcast;
    uint16_t last_state_age, last_state_len;
} pstat_t;

static pstat_t s_ps[SW_PEERS_MAX];

static pstat_t *ps_get(const uint8_t mac[SW_MAC_LEN])
{
    pstat_t *free_slot = NULL;
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        if (s_ps[i].used && sw_mac_equal(s_ps[i].mac, mac)) {
            return &s_ps[i];
        }
        if (!s_ps[i].used && free_slot == NULL) {
            free_slot = &s_ps[i];
        }
    }
    if (free_slot != NULL) {
        memset(free_slot, 0, sizeof *free_slot);
        free_slot->used = true;
        memcpy(free_slot->mac, mac, SW_MAC_LEN);
    }
    return free_slot;
}

/* ------------------------------------------------------------------ engine events (mesh task) */

static char s_line[LINE_MAX_LEN];          /* the mesh task is the only user */

static void ev_begin(jb_t *j, const char *evt)
{
    j->b = s_line;
    j->cap = sizeof s_line;
    j->n = 0;
    j->ovf = false;
    jf(j, "{\"evt\":\"%s\",\"t\":%lu", evt, (unsigned long)now_ms());
}

static void ev_end(jb_t *j)
{
    jf(j, "}\n");
    if (!j->ovf) {
        emit(s_line, j->n);
    }
}

static void d_join(void *c, const sw_peer_t *p)
{
    (void)c;
    char m[18];
    jb_t j;
    mac_str(m, p->mac);
    ev_begin(&j, "dbg_join");
    jf(&j, ",\"mac\":\"%s\",\"id\":\"%s\",\"rssi\":%d", m, p->id, p->rssi_last);
    ev_end(&j);
}

static void d_leave(void *c, const sw_peer_t *p)
{
    (void)c;
    char m[18];
    jb_t j;
    mac_str(m, p->mac);
    ev_begin(&j, "dbg_leave");
    jf(&j, ",\"mac\":\"%s\",\"id\":\"%s\",\"silent_ms\":%lu,\"rx\":%lu,\"lost\":%lu", m, p->id,
       (unsigned long)(now_ms() - p->last_seen_ms), (unsigned long)p->rx_frames, (unsigned long)p->lost);
    ev_end(&j);
}

static void d_id(void *c, const sw_peer_t *p, const char *old)
{
    (void)c;
    char m[18];
    jb_t j;
    mac_str(m, p->mac);
    ev_begin(&j, "dbg_id");
    jf(&j, ",\"mac\":\"%s\",\"old\":\"%s\",\"id\":\"%s\"", m, old, p->id);
    ev_end(&j);
}

static void d_dup(void *c, const uint8_t src[SW_MAC_LEN], const char *id)
{
    (void)c;
    char m[18];
    jb_t j;
    mac_str(m, src);
    ev_begin(&j, "dbg_dup");
    jf(&j, ",\"mac\":\"%s\",\"id\":\"%s\"", m, id);
    ev_end(&j);
}

static void d_msg(void *c, const uint8_t src[SW_MAC_LEN], bool uni, uint16_t seq, const uint8_t *pl, size_t len, int8_t rssi)
{
    (void)c;
    char m[18];
    jb_t j;
    uint32_t tag = 0;
    if (len >= 4) {
        tag = (uint32_t)pl[0] | (uint32_t)pl[1] << 8 | (uint32_t)pl[2] << 16 | (uint32_t)pl[3] << 24;
    }
    pstat_t *p = ps_get(src);
    if (p != NULL) {
        if (uni) {
            p->msg_uni++;
        } else {
            p->msg_bcast++;
        }
    }
    mac_str(m, src);
    ev_begin(&j, "dbg_msg");
    jf(&j, ",\"src\":\"%s\",\"uni\":%s,\"seq\":%u,\"len\":%u,\"tag\":%lu,\"rssi\":%d", m, uni ? "true" : "false",
       (unsigned)seq, (unsigned)len, (unsigned long)tag, rssi);
    ev_end(&j);
}

static void d_state(void *c, const uint8_t src[SW_MAC_LEN], uint16_t age, const uint8_t *blob, size_t len, int8_t rssi)
{
    (void)c; (void)blob; (void)rssi;       /* 10 Hz per peer: counted, reported in dbg_status, not one line per frame */
    pstat_t *p = ps_get(src);
    if (p != NULL) {
        p->state_rx++;
        p->last_state_age = age;
        p->last_state_len = (uint16_t)len;
    }
}

static const sw_mesh_sink_t k_dbg_sink = {d_join, d_leave, d_id, d_msg, d_state, d_dup, NULL};

/* ------------------------------------------------------------------ dbg_state hold + 1 Hz dbg_status (mesh task) */

static uint8_t           s_hold[SW_AIR_STATE_MAX];     /* fixed pattern: byte i = i. Only s_hold_len changes */
static volatile uint16_t s_hold_len;                   /* 0 = off */

static void status_line(sw_mesh_t *m)
{
    mesh_esp_stats_t st;
    mesh_esp_radio_t rd;
    char mac[18];
    jb_t j;
    const sw_mesh_counters_t *k = sw_mesh_counters(m);
    mesh_esp_stats(&st);
    mesh_esp_radio_info(&rd);
    mac_str(mac, m->own);
    uint32_t t = now_ms();
    ev_begin(&j, "dbg_status");
    jf(&j, ",\"up_ms\":%lu,\"id\":\"%s\",\"mac\":\"%s\",\"ch\":%u,\"txp\":%d,\"cc\":\"%s\",\"schan\":%u,\"nchan\":%u",
       (unsigned long)t, sw_mesh_get_id(m), mac, rd.channel, rd.tx_power, rd.country, rd.schan, rd.nchan);
    const sw_mesh_cfg_t *cf = sw_mesh_config(m);
    jf(&j, ",\"t0\":%lu,\"cfg\":{\"announce\":%lu,\"timeout\":%lu,\"state_hz\":%u,\"state_age\":%lu,\"swarm\":%u}",
       (unsigned long)st.start_ms, (unsigned long)cf->announce_ms, (unsigned long)cf->peer_timeout_ms,
       cf->state_hz, (unsigned long)cf->state_max_age_ms, cf->swarm_id);
    jf(&j, ",\"heap\":%lu,\"heap_min\":%lu,\"stk_mesh\":%lu,\"stk_wr\":%lu,\"time\":%lu,\"synced\":%s",
       (unsigned long)st.heap_free, (unsigned long)st.heap_min, (unsigned long)st.task_stack_hwm,
       (unsigned long)(s_wtask != NULL ? uxTaskGetStackHighWaterMark(s_wtask) : 0),
       (unsigned long)sw_mesh_time_now(m), sw_mesh_time_synced(m) ? "true" : "false");
    jf(&j, ",\"cnt\":{\"tx_announce\":%lu,\"tx_state\":%lu,\"tx_msg_uni\":%lu,\"tx_msg_bcast\":%lu,\"tx_radio_fail\":%lu,"
           "\"st_uni_ok\":%lu,\"st_uni_fail\":%lu,\"st_bc_ok\":%lu,\"st_bc_fail\":%lu,\"st_unk\":%lu,\"st_lost\":%lu,\"st_nomatch\":%lu,\"stale\":%lu,"
           "\"rx_ok\":%lu,\"rx_own\":%lu,\"rx_bad_len\":%lu,\"rx_bad_swarm\":%lu,\"rx_bad_ver\":%lu,\"rx_bad_type\":%lu,"
           "\"rx_bad_pl\":%lu,\"rx_full\":%lu,\"rx_seq_dup\":%lu,\"rx_seq_old\":%lu,\"rx_dup_id\":%lu,"
           "\"joins\":%lu,\"leaves\":%lu}",
       (unsigned long)k->tx_announce, (unsigned long)k->tx_state, (unsigned long)k->tx_msg_uni,
       (unsigned long)k->tx_msg_bcast, (unsigned long)k->tx_radio_fail, (unsigned long)k->tx_status_uni_ok,
       (unsigned long)k->tx_status_uni_fail, (unsigned long)k->tx_status_bcast_ok, (unsigned long)k->tx_status_bcast_fail,
       (unsigned long)k->tx_status_unknown, (unsigned long)k->tx_status_lost, (unsigned long)k->tx_status_nomatch,
       (unsigned long)k->state_stale_skips, (unsigned long)k->rx_ok,
       (unsigned long)k->rx_own, (unsigned long)k->rx_bad_len, (unsigned long)k->rx_bad_swarm,
       (unsigned long)k->rx_bad_version, (unsigned long)k->rx_bad_type, (unsigned long)k->rx_bad_payload,
       (unsigned long)k->rx_peers_full, (unsigned long)k->rx_seq_dup, (unsigned long)k->rx_seq_old,
       (unsigned long)k->rx_dup_id, (unsigned long)k->peer_joins, (unsigned long)k->peer_leaves);
    jf(&j, ",\"glue\":{\"rx_cb\":%lu,\"rx_q_drops\":%lu,\"txs_cb\":%lu,\"txs_q_drops\":%lu,\"cmd_q_drops\":%lu,"
           "\"cmd_failed\":%lu,\"send_ok\":%lu,\"send_fail\":%lu,\"peer_add\":%lu,\"peer_add_lazy\":%lu,"
           "\"peer_add_fail\":%lu,\"peer_full\":%lu,\"peer_del\":%lu,\"loops\":%lu,\"gap_max\":%lu,\"last_err\":%ld,"
           "\"out_drops\":%lu}",
       (unsigned long)st.rx_cb, (unsigned long)st.rx_q_drops, (unsigned long)st.txs_cb, (unsigned long)st.txs_q_drops,
       (unsigned long)st.cmd_q_drops, (unsigned long)st.cmd_failed, (unsigned long)st.radio_send_ok,
       (unsigned long)st.radio_send_fail, (unsigned long)st.peer_add, (unsigned long)st.peer_add_lazy,
       (unsigned long)st.peer_add_fail, (unsigned long)st.peer_full, (unsigned long)st.peer_del,
       (unsigned long)st.loops, (unsigned long)st.loop_gap_ms_max, (long)st.last_send_err, (unsigned long)s_out_drops);
    jf(&j, ",\"ev\":{\"join\":%lu,\"leave\":%lu,\"id\":%lu,\"msg\":%lu,\"state\":%lu,\"dup\":%lu},\"peers\":[",
       (unsigned long)st.ev_join, (unsigned long)st.ev_leave, (unsigned long)st.ev_id, (unsigned long)st.ev_msg,
       (unsigned long)st.ev_state, (unsigned long)st.ev_dup);
    if (j.ovf) {
        return;                              /* cannot happen with the sizes above; never emit broken JSON */
    }
    bool first = true;
    for (unsigned i = 0; i < sw_mesh_peer_total(m); i++) {
        const sw_peer_t *p = sw_mesh_peer_at(m, i);
        if (p == NULL) {
            break;
        }
        if (p->state != SW_PEER_ACTIVE) {
            continue;                        /* the test tool lists the peers that are on the air now */
        }
        const pstat_t *ps = ps_get(p->mac);
        char pm[18];
        char one[400];
        mac_str(pm, p->mac);
        int n = snprintf(one, sizeof one,
                         "%s{\"mac\":\"%s\",\"id\":\"%s\",\"rssi\":%d,\"avg\":%d,\"age\":%lu,\"rx\":%lu,\"stream\":%lu,"
                         "\"lost\":%lu,\"dup\":%lu,\"old\":%lu,\"resync\":%lu,\"txok\":%lu,\"txfail\":%lu,"
                         "\"state_rx\":%lu,\"state_age\":%u,\"state_len\":%u,\"msg_uni\":%lu,\"msg_bc\":%lu}",
                         first ? "" : ",", pm, p->id, p->rssi_last, p->rssi_avg, (unsigned long)(t - p->last_seen_ms),
                         (unsigned long)p->rx_frames, (unsigned long)p->rx_stream, (unsigned long)p->lost,
                         (unsigned long)p->seq_dups, (unsigned long)p->seq_old, (unsigned long)p->seq_resyncs,
                         (unsigned long)p->tx_ok, (unsigned long)p->tx_fail,
                         ps != NULL ? (unsigned long)ps->state_rx : 0UL, ps != NULL ? ps->last_state_age : 0,
                         ps != NULL ? ps->last_state_len : 0, ps != NULL ? (unsigned long)ps->msg_uni : 0UL,
                         ps != NULL ? (unsigned long)ps->msg_bcast : 0UL);
        if (n < 0 || (size_t)n >= sizeof one || j.n + (size_t)n + 4 >= j.cap) {
            break;                           /* no room: drop the rest of the peers, the JSON stays valid */
        }
        jf(&j, "%s", one);
        first = false;
    }
    jf(&j, "]");
    ev_end(&j);
}

static void on_cycle(void *ctx, sw_mesh_t *m)
{
    (void)ctx;
    static uint32_t last_status, last_hold;
    uint32_t t = now_ms();
    if (s_hold_len > 0 && (uint32_t)(t - last_hold) >= HOLD_MS) {
        last_hold = t;
        sw_mesh_set_state(m, s_hold, s_hold_len);      /* we are in the mesh task: the engine API is called directly */
    }
    if ((uint32_t)(t - last_status) >= STATUS_MS) {
        last_status = t;
        status_line(m);
    }
}

void mesh_dbg_install(mesh_esp_config_t *c)
{
    for (unsigned i = 0; i < sizeof s_hold; i++) {
        s_hold[i] = (uint8_t)i;
    }
    s_mb = xMessageBufferCreateStatic(MB_BYTES, s_mb_mem, &s_mbs);
    s_push_mtx = xSemaphoreCreateMutexStatic(&s_push_mtx_buf);
    s_wtask = xTaskCreateStatic(writer_task, "dbgout", WRITER_STACK, NULL, WRITER_PRIO, s_wstack, &s_wtcb);
    c->hooks.sink = &k_dbg_sink;
    c->hooks.sink_ctx = NULL;
    c->hooks.on_cycle = on_cycle;
    c->hooks.cycle_ctx = NULL;
}

/* ------------------------------------------------------------------ test commands (link task) */

static void ack(const char *cmd, bool ok, const char *err)
{
    static char line[160];
    jb_t j = {line, sizeof line, 0, false};
    jf(&j, "{\"evt\":\"dbg_ack\",\"cmd\":\"%s\",\"ok\":%s", cmd, ok ? "true" : "false");
    if (err != NULL) {
        jf(&j, ",\"err\":\"%s\"", err);
    }
    jf(&j, "}\n");
    if (!j.ovf) {
        emit(line, j.n);
    }
}

static bool parse_mac(const char *s, uint8_t out[SW_MAC_LEN])
{
    if (strlen(s) != 17) {
        return false;
    }
    for (int i = 0; i < SW_MAC_LEN; i++) {
        const char *p = s + 3 * i;
        if (!isxdigit((unsigned char)p[0]) || !isxdigit((unsigned char)p[1]) || (i < 5 && p[2] != ':')) {
            return false;
        }
        unsigned v;
        if (sscanf(p, "%2x", &v) != 1) {
            return false;
        }
        out[i] = (uint8_t)v;
    }
    return true;
}

/* int field in [lo, hi], or `def` when absent; false when present but wrong */
static bool get_int(const sw_mj_doc_t *d, const char *key, int64_t lo, int64_t hi, int64_t def, int64_t *out)
{
    const sw_mj_field_t *f = sw_mj_find(d, key);
    if (f == NULL) {
        *out = def;
        return true;
    }
    if (f->type != SW_MJ_INT || f->ovf || f->i < lo || f->i > hi) {
        return false;
    }
    *out = f->i;
    return true;
}

static void cmd_send(const sw_mj_doc_t *d)
{
    static uint8_t pay[SW_AIR_PAYLOAD_MAX];
    int64_t len, tag;
    uint8_t dst[SW_MAC_LEN];
    const sw_mj_field_t *f = sw_mj_find(d, "dst");
    bool bcast;
    if (f == NULL || f->type != SW_MJ_STR || !get_int(d, "len", 0, SW_AIR_PAYLOAD_MAX, 16, &len) ||
        !get_int(d, "tag", 0, 0xFFFFFFFFLL, 0, &tag)) {
        ack("dbg_send", false, "arg");
        return;
    }
    bcast = strcmp(f->s, "bcast") == 0;
    if (!bcast && !parse_mac(f->s, dst)) {
        ack("dbg_send", false, "dst");
        return;
    }
    for (int64_t i = 0; i < len; i++) {            /* LE tag in bytes 0..3, then a recognisable fill */
        pay[i] = i < 4 ? (uint8_t)(tag >> (8 * i)) : (uint8_t)(0xA0 + i);
    }
    bool ok = bcast ? mesh_esp_broadcast(pay, (size_t)len) : mesh_esp_send(dst, pay, (size_t)len);
    ack("dbg_send", ok, ok ? NULL : "queue");
}

static void cmd_state(const sw_mj_doc_t *d)
{
    int64_t len;
    if (!get_int(d, "len", 0, SW_AIR_STATE_MAX, 16, &len)) {
        ack("dbg_state", false, "arg");
        return;
    }
    bool ok = mesh_esp_set_state(s_hold, (size_t)len);   /* now; on_cycle then refreshes it every HOLD_MS while len > 0 */
    s_hold_len = (uint16_t)len;
    ack("dbg_state", ok, ok ? NULL : "queue");
}

static void cmd_radio(const sw_mj_doc_t *d)
{
    int64_t ch, txp;
    /* "txp" stays in the driver's 0.25 dBm units here (the tools/meshtest.py power sweep and the read-back use them);
     * the mesh config is in dBm, so it is divided by 4 (a value under 4 would round to "unchanged": refused). */
    if (!get_int(d, "ch", 0, SW_CFG_CHANNEL_MAX, 0, &ch) || !get_int(d, "txp", 0, SW_CFG_TXPOWER_MAX * 4, 0, &txp) ||
        (txp != 0 && txp < 4)) {
        ack("dbg_radio", false, "arg");
        return;
    }
    bool ok = mesh_esp_set_radio((uint8_t)ch, (uint8_t)(txp / 4));
    ack("dbg_radio", ok, ok ? NULL : "arg");
}

static void handle_line(const char *line, size_t len)
{
    static sw_mj_doc_t doc;
    if (strstr(line, "\"dbg_") == NULL || sw_mj_parse(&doc, line, len) != SW_MJ_OK) {
        return;                              /* a v1 command or noise: not ours */
    }
    const sw_mj_field_t *c = sw_mj_find(&doc, "cmd");
    if (c == NULL || c->type != SW_MJ_STR) {
        return;
    }
    if (strcmp(c->s, "dbg_send") == 0) {
        cmd_send(&doc);
    } else if (strcmp(c->s, "dbg_state") == 0) {
        cmd_state(&doc);
    } else if (strcmp(c->s, "dbg_radio") == 0) {
        cmd_radio(&doc);
    }
}

void mesh_dbg_feed(const uint8_t *buf, size_t n)
{
    static char in[IN_MAX];
    static size_t used;
    static bool overflow;
    for (size_t i = 0; i < n; i++) {
        char ch = (char)buf[i];
        if (ch == '\n') {
            if (!overflow && used > 0) {
                in[used] = '\0';
                handle_line(in, used);
            }
            used = 0;
            overflow = false;
        } else if (ch != '\r') {
            if (used < sizeof in - 1) {
                in[used++] = ch;
            } else {
                overflow = true;
            }
        }
    }
}

#else
typedef int mesh_dbg_not_built;   /* keeps the translation unit non-empty in the release build */
#endif
