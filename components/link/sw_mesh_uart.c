#include "sw_mesh_uart.h"

#include <string.h>

/* ------------------------------------------------------------------ locking */

static void lock(sw_mesh_uart_t *u) { if (u->hal.lock != NULL) u->hal.lock(u->hal.ctx); }
static void unlock(sw_mesh_uart_t *u) { if (u->hal.unlock != NULL) u->hal.unlock(u->hal.ctx); }

/* ------------------------------------------------------------------ index queues (callers hold the lock) */

static void ix_init(sw_uart_ix_t *q, unsigned depth)
{
    q->n = 0;
    q->nfree = (uint8_t)depth;
    for (unsigned i = 0; i < depth; i++) {
        q->freel[i] = (uint8_t)i;
    }
}

static unsigned ix_push(sw_uart_ix_t *q)             /* the caller checked there is room */
{
    unsigned slot = q->freel[--q->nfree];
    q->order[q->n++] = (uint8_t)slot;
    return slot;
}

static unsigned ix_take(sw_uart_ix_t *q, unsigned pos)   /* remove the entry at position pos (0 = oldest), free its slot */
{
    unsigned slot = q->order[pos];
    q->n--;
    memmove(&q->order[pos], &q->order[pos + 1], (unsigned)(q->n - pos));
    q->freel[q->nfree++] = (uint8_t)slot;
    return slot;
}

/* drop the oldest peer_state line; false if none is queued */
static bool evict_state(sw_mesh_uart_t *u)
{
    for (unsigned pos = 0; pos < u->eix.n; pos++) {
        if (u->evt[u->eix.order[pos]].state) {
            (void)ix_take(&u->eix, pos);
            u->states--;
            u->st.state_dropped++;
            u->st.uart_drops++;
            return true;
        }
    }
    return false;
}

/* slots a reliable line can use right now: the free ones plus the ones held by droppable peer_state lines */
static unsigned evt_room(const sw_mesh_uart_t *u)
{
    return SW_UART_EVT_DEPTH - (unsigned)(u->eix.n - u->states);
}

static unsigned rep_free(const sw_mesh_uart_t *u)
{
    return SW_UART_REPLY_DEPTH - u->rix.n - u->sends;
}

/* ------------------------------------------------------------------ queueing (formatted line in u->out) */

static void push_event(sw_mesh_uart_t *u, bool state, int len)
{
    if (len <= 0) {
        u->st.fmt_failed++;                 /* a formatter overflowed its slot: a bug the worst-case tests exist to catch */
        return;
    }
    lock(u);
    if (state) {
        if (u->eix.n >= SW_UART_EVT_DROP_AT && !evict_state(u)) {
            u->st.state_dropped++;          /* above the 75 % mark with no older state to give way: this one is dropped */
            u->st.uart_drops++;
            unlock(u);
            return;
        }
    } else if (u->eix.n >= SW_UART_EVT_DEPTH && !evict_state(u)) {
        u->st.lost_reliable++;              /* admission control makes this unreachable */
        unlock(u);
        return;
    }
    sw_uart_evt_t *e = &u->evt[ix_push(&u->eix)];
    e->len = (uint16_t)len;
    e->state = state ? 1 : 0;
    memcpy(e->data, u->out, (size_t)len);
    if (state) {
        u->states++;
    }
    unlock(u);
}

static void push_reply(sw_mesh_uart_t *u, int len)
{
    if (len <= 0) {
        u->st.fmt_failed++;
        return;
    }
    lock(u);
    if (u->rix.n >= SW_UART_REPLY_DEPTH) {
        u->st.lost_reliable++;
    } else {
        sw_uart_reply_t *r = &u->rep[ix_push(&u->rix)];
        r->len = (uint16_t)len;
        memcpy(r->data, u->out, (size_t)len);
    }
    unlock(u);
}

static void reply_error(sw_mesh_uart_t *u, const char *reason, const char *cmd, const char *field, int32_t rid)
{
    push_reply(u, sw_fmt_error(u->out, sizeof u->out, reason, cmd, field, rid));
}

/* event lines are formatted into a slot-sized window of u->out, so an oversized line fails loudly instead of being cut */
#define EVT_CAP SW_UART_EVT_MAX

/* ------------------------------------------------------------------ engine events -> lines */

static void peer_line(sw_mesh_uart_t *u, const char *id, const uint8_t *mac, bool joined)
{
    char m[18]; sw_fmt_mac(m, mac);
    push_event(u, false, sw_fmt_peer(u->out, EVT_CAP, id, m, joined));
}
static void on_join(void *ctx, const sw_peer_t *p) { peer_line(ctx, p->id, p->mac, true); }
static void on_leave(void *ctx, const sw_peer_t *p) { peer_line(ctx, p->id, p->mac, false); }
/* A known board changed its id: the old id is gone, the new one appeared. */
static void on_id(void *ctx, const sw_peer_t *p, const char *old)
{
    if (old[0] != '\0') {
        peer_line(ctx, old, p->mac, false);
    }
    peer_line(ctx, p->id, p->mac, true);
}

/* The second validation of radio data before it may be embedded in a UART line: one JSON object of at most 180 bytes on
 * one physical line. A frame from another drone is never trusted (a corrupt or hostile one must not inject text). */
static bool object_ok(sw_mesh_uart_t *u, const uint8_t *data, size_t len)
{
    if (data == NULL || len < 2 || len > SW_AIR_DATA_MAX) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        if (data[i] == '\n' || data[i] == '\r') {
            return false;
        }
    }
    return sw_mj_parse(&u->doc, (const char *)data, len) == SW_MJ_OK;
}

static void packet(sw_mesh_uart_t *u, const uint8_t *src, bool state, bool uni, uint16_t seq_or_age, const uint8_t *data,
                   size_t len, int8_t rssi)
{
    if (!object_ok(u, data, len)) {
        u->st.invalid_air++;
        return;
    }
    const sw_peer_t *p = sw_mesh_peer_find(u->mesh, src);
    if (p == NULL) {
        return;                                     /* the engine delivers only for table entries: cannot happen */
    }
    char mac[18]; sw_fmt_mac(mac, src);
    /* rx.to (contract 8.2): the air frame's UNICAST flag says whether it was sent to us alone, and then it was sent to our id */
    const char *to = uni ? sw_mesh_get_id(u->mesh) : "*";
    push_event(u, state, sw_fmt_mesh_packet(u->out, EVT_CAP, state, p->id, to, mac, rssi, seq_or_age, data, len));
}
static void on_msg(void *ctx, const uint8_t *src, bool uni, uint16_t seq, const uint8_t *data, size_t len, int8_t rssi)
{
    packet(ctx, src, false, uni, seq, data, len, rssi);
}
static void on_state(void *ctx, const uint8_t *src, uint16_t age, const uint8_t *data, size_t len, int8_t rssi)
{
    packet(ctx, src, true, false, age, data, len, rssi);
}
static void on_dup(void *ctx, const uint8_t *src, const char *id)
{
    sw_mesh_uart_t *u = ctx;
    char mac[18]; sw_fmt_mac(mac, src);
    push_event(u, false, sw_fmt_dup_id(u->out, EVT_CAP, id, mac));
}

/* the result of an API send: resolve the slot, answer with the rid the Pi gave (the reply slot was reserved) */
static void on_sent(void *ctx, uint16_t seq, bool uni, bool ok, sw_sent_reason_t reason)
{
    (void)reason;
    sw_mesh_uart_t *u = ctx;
    for (unsigned i = 0; i < SW_UART_SENDS_MAX; i++) {
        sw_uart_send_t *s = &u->send[i];
        if (s->used && s->seq == seq && s->unicast == uni) {
            int32_t rid = s->rid;
            lock(u);
            s->used = false;
            u->sends--;
            unlock(u);
            push_reply(u, sw_fmt_sent(u->out, sizeof u->out, seq, ok, ok ? NULL : "tx_fail", rid));
            return;
        }
    }
}

const sw_mesh_sink_t sw_mesh_uart_sink = {on_join, on_leave, on_id, on_msg, on_state, on_dup, on_sent};

void sw_mesh_uart_init(sw_mesh_uart_t *u, sw_mesh_t *mesh, const sw_mesh_uart_hal_t *hal)
{
    memset(u, 0, sizeof *u);
    u->mesh = mesh;
    if (hal != NULL) {
        u->hal = *hal;
    }
    ix_init(&u->eix, SW_UART_EVT_DEPTH);
    ix_init(&u->rix, SW_UART_REPLY_DEPTH);
    u->next_status_ms = 0;
    u->resumed = true;                              /* the first cycle anchors the status schedule */
}

/* ------------------------------------------------------------------ link task side */

bool sw_mesh_uart_submit(sw_mesh_uart_t *u, const sw_cmd_t *c)
{
    lock(u);
    if (u->ring_n >= SW_UART_CMD_DEPTH) {
        u->st.cmd_rejected++;
        unlock(u);
        return false;
    }
    sw_uart_cmd_t *r = &u->ring[(u->ring_head + u->ring_n) % SW_UART_CMD_DEPTH];
    memset(r, 0, sizeof *r);
    r->kind = (uint8_t)c->kind;
    r->rid = (int32_t)c->rid;
    r->mask = c->mesh_mask;
    r->channel = c->mesh.channel;
    r->tx_power_dbm = c->mesh.tx_power_dbm;
    r->state_hz = c->mesh.state_hz;
    r->state_max_age_ms = c->mesh.state_max_age_ms;
    r->peer_timeout_ms = c->mesh.peer_timeout_ms;
    r->announce_ms = c->mesh.announce_ms;
    memcpy(r->to, c->to, sizeof r->to);
    r->data_len = c->data_len > SW_AIR_DATA_MAX ? (uint16_t)(SW_AIR_DATA_MAX + 1) : (uint16_t)c->data_len;
    if (c->data_len <= SW_AIR_DATA_MAX) {
        memcpy(r->data, c->data, c->data_len);
    }
    u->ring_n++;
    unlock(u);
    return true;
}

void sw_mesh_uart_pause(sw_mesh_uart_t *u, bool paused)
{
    lock(u);
    if (paused && !u->paused) {
        while (evict_state(u)) {}                   /* old states must not appear after the OTA, they are counted */
    }
    if (!paused && u->paused) {
        u->resumed = true;
    }
    u->paused = paused;
    unlock(u);
}

/* A `send` is on its way (in the command ring, or sent and not yet answered): its `sent` is due within the contract's 100 ms, measured
 * at the wire, so the link task must not start a long event line meanwhile (sw_mesh_cfg.h, "The `sent` budget"). Not while the event
 * queue is 75 % full: then the UART is overloaded already, uart_drops are counted, and events must keep moving. Caller holds the lock. */
static bool hold_events(const sw_mesh_uart_t *u)
{
    if (u->eix.n >= SW_UART_EVT_DROP_AT) {
        return false;
    }
    if (u->sends != 0) {
        return true;
    }
    for (unsigned i = 0; i < u->ring_n; i++) {
        if (u->ring[(u->ring_head + i) % SW_UART_CMD_DEPTH].kind == SW_CMD_SEND) {
            return true;
        }
    }
    return false;
}

int sw_mesh_uart_poll(sw_mesh_uart_t *u, char *out, size_t cap)
{
    int n = 0;
    lock(u);
    if (!u->paused) {
        if (u->rix.n != 0) {
            sw_uart_reply_t *r = &u->rep[u->rix.order[0]];
            if (r->len <= cap) {
                n = r->len;
                memcpy(out, r->data, (size_t)n);
                (void)ix_take(&u->rix, 0);
            }
        } else if (u->eix.n != 0 && !hold_events(u)) {
            sw_uart_evt_t *e = &u->evt[u->eix.order[0]];
            if (e->len <= cap) {
                n = e->len;
                memcpy(out, e->data, (size_t)n);
                if (e->state) {
                    u->states--;
                }
                (void)ix_take(&u->eix, 0);
            }
        }
        if (n > 0) {
            u->st.lines_polled++;
        }
    }
    unlock(u);
    return n;
}

bool sw_mesh_uart_pending(sw_mesh_uart_t *u)
{
    lock(u);
    bool p = !u->paused && (u->rix.n != 0 || (u->eix.n != 0 && !hold_events(u)));
    unlock(u);
    return p;
}

/* ------------------------------------------------------------------ mesh task side: commands */

static const char *cfg_err_field(sw_mesh_cfg_err_t e)
{
    switch (e) {
    case SW_CFG_E_CHANNEL:    return "channel";
    case SW_CFG_E_TX_POWER:   return "tx_power_dbm";
    case SW_CFG_E_ANNOUNCE:   return "announce_ms";
    case SW_CFG_E_STATE_HZ:   return "state_hz";
    case SW_CFG_E_STATE_AGE:  return "state_max_age_ms";
    default:                  return "peer_timeout_ms";   /* also SW_CFG_E_TIMEOUT_VS_ANNOUNCE (contract 8.2a) */
    }
}

static int effective_power(const sw_mesh_uart_t *u)
{
    return u->hal.tx_power_dbm != NULL ? u->hal.tx_power_dbm(u->hal.ctx) : sw_mesh_config(u->mesh)->tx_power_dbm;
}

static bool id_missing(const sw_mesh_uart_t *u)
{
    return sw_mesh_config(u->mesh)->tx_requires_id && sw_mesh_get_id(u->mesh)[0] == '\0';
}

static void send_failed(sw_mesh_uart_t *u, bool uni, const char *reason, int32_t rid)
{
    push_reply(u, sw_fmt_sent(u->out, sizeof u->out, sw_mesh_next_seq(u->mesh, uni), false, reason, rid));
}

static void do_mesh_config(sw_mesh_uart_t *u, const sw_uart_cmd_t *c)
{
    const sw_mesh_cfg_t *cur = sw_mesh_config(u->mesh);
    sw_mesh_cfg_t n = *cur;
    if (c->mask & SW_MESH_CFG_CHANNEL) n.channel = c->channel;
    if (c->mask & SW_MESH_CFG_POWER) n.tx_power_dbm = c->tx_power_dbm;
    if (c->mask & SW_MESH_CFG_HZ) n.state_hz = c->state_hz;
    if (c->mask & SW_MESH_CFG_AGE) n.state_max_age_ms = c->state_max_age_ms;
    if (c->mask & SW_MESH_CFG_TIMEOUT) n.peer_timeout_ms = c->peer_timeout_ms;
    if (c->mask & SW_MESH_CFG_ANNOUNCE) n.announce_ms = c->announce_ms;
    sw_mesh_cfg_err_t e = sw_mesh_cfg_validate(&n);
    if (e != SW_CFG_OK) {                           /* nothing is changed (contract 8.2a) */
        reply_error(u, "bad_arg", "mesh_config", cfg_err_field(e), c->rid);
        return;
    }
    bool radio = n.channel != cur->channel || n.tx_power_dbm != cur->tx_power_dbm;
    if (radio && u->hal.configure != NULL && !u->hal.configure(u->hal.ctx, &n)) {
        reply_error(u, "bad_arg", "mesh_config", n.channel != cur->channel ? "channel" : "tx_power_dbm", c->rid);
        return;
    }
    (void)sw_mesh_set_config(u->mesh, &n);
    push_reply(u, sw_fmt_mesh_config(u->out, sizeof u->out, &n, effective_power(u), c->rid));
}

static void do_send(sw_mesh_uart_t *u, const sw_uart_cmd_t *c)
{
    bool uni = strcmp(c->to, "*") != 0;
    if (c->data_len > SW_AIR_DATA_MAX) {
        send_failed(u, uni, "too_big", c->rid);
        return;
    }
    if (id_missing(u)) {                            /* contract 8.3 */
        reply_error(u, "bad_arg", "send", "id", c->rid);
        return;
    }
    if (u->sends >= SW_UART_SENDS_MAX) {
        send_failed(u, uni, "queue_full", c->rid);
        return;
    }
    const sw_peer_t *p = uni ? sw_mesh_peer_find_id(u->mesh, c->to) : NULL;
    if (uni && p == NULL) {
        send_failed(u, uni, "no_peer", c->rid);
        return;
    }
    uint16_t seq = 0;
    sw_mesh_err_t r = uni ? sw_mesh_send(u->mesh, p->mac, c->data, c->data_len, &seq)
                          : sw_mesh_broadcast(u->mesh, c->data, c->data_len, &seq);
    if (r == SW_MESH_OK) {                          /* exactly one on_sent follows */
        for (unsigned i = 0; i < SW_UART_SENDS_MAX; i++) {
            if (!u->send[i].used) {
                lock(u);
                u->send[i].used = true;
                u->send[i].unicast = uni;
                u->send[i].seq = seq;
                u->send[i].rid = c->rid;
                u->sends++;
                unlock(u);
                break;
            }
        }
        return;
    }
    if (r == SW_MESH_E_NO_ID) {
        reply_error(u, "bad_arg", "send", "id", c->rid);
    } else {
        send_failed(u, uni, r == SW_MESH_E_NO_PEER ? "no_peer" : r == SW_MESH_E_TOO_BIG ? "too_big" :
                            r == SW_MESH_E_QUEUE_FULL ? "queue_full" : "tx_fail", c->rid);
    }
}

static void do_set_state(sw_mesh_uart_t *u, const sw_uart_cmd_t *c)
{
    if (c->data_len > SW_AIR_DATA_MAX) {
        reply_error(u, "too_big", "set_state", NULL, c->rid);
        return;
    }
    sw_mesh_err_t r = id_missing(u) ? SW_MESH_E_NO_ID : sw_mesh_set_state(u->mesh, c->data, c->data_len);
    if (r == SW_MESH_E_NO_ID) {
        reply_error(u, "bad_arg", "set_state", "id", c->rid);
    } else if (r != SW_MESH_OK) {
        reply_error(u, "bad_arg", "set_state", "data", c->rid);   /* unreachable: the length and the pointer are checked */
    }                                               /* success: no reply, it may come at 10 Hz */
}

static void do_peers(sw_mesh_uart_t *u, const sw_uart_cmd_t *c)
{
    sw_peers_view_t v;                              /* one snapshot: the parts are written back-to-back (contract 8.1a) */
    if (!sw_fmt_peers_begin(&v, u->mesh, sizeof u->out, c->rid)) {
        u->st.fmt_failed++;
        return;
    }
    while (!sw_fmt_peers_done(&v)) {
        int n = sw_fmt_peers_line(u->out, sizeof u->out, u->mesh, &v);
        if (n <= 0) {
            u->st.fmt_failed++;
            return;
        }
        push_reply(u, n);
    }
}

static void do_status(sw_mesh_uart_t *u, int32_t rid)
{
    push_reply(u, sw_fmt_status(u->out, sizeof u->out, u->mesh, u->st.uart_drops, effective_power(u),
                                sw_mesh_now_ms(u->mesh), rid));
}

/* replies one command can need: `peers` up to SW_UART_PEERS_LINES, everything else one (a send reserves its `sent`) */
static unsigned reply_need(const sw_uart_cmd_t *c)
{
    return c->kind == SW_CMD_PEERS ? SW_UART_PEERS_LINES : 1;
}

/* execute the oldest queued command if the reply queue has room for all it can produce; false = wait */
static bool run_one_command(sw_mesh_uart_t *u)
{
    lock(u);
    if (u->ring_n == 0) {
        unlock(u);
        return false;
    }
    u->cur = u->ring[u->ring_head];
    bool paused = u->paused;
    unlock(u);
    const sw_uart_cmd_t *c = &u->cur;
    if (rep_free(u) < (paused ? 1u : reply_need(c))) {
        return false;
    }
    if (paused) {                                   /* contract 8.2a */
        reply_error(u, "busy", sw_cmd_name((sw_cmd_kind_t)c->kind), NULL, c->rid);
    } else {
        switch ((sw_cmd_kind_t)c->kind) {
        case SW_CMD_MESH_CONFIG: do_mesh_config(u, c); break;
        case SW_CMD_SEND:        do_send(u, c); break;
        case SW_CMD_SET_STATE:   do_set_state(u, c); break;
        case SW_CMD_PEERS:       do_peers(u, c); break;
        case SW_CMD_STATUS:      do_status(u, c->rid); break;
        default:                 reply_error(u, "unknown_cmd", sw_cmd_name((sw_cmd_kind_t)c->kind), NULL, c->rid); break;
        }
    }
    lock(u);
    u->ring_head = (uint8_t)((u->ring_head + 1) % SW_UART_CMD_DEPTH);
    u->ring_n--;
    unlock(u);
    return true;
}

/* ------------------------------------------------------------------ mesh task side: the loop */

/* active peers that sw_mesh_tick() is about to report as lost (each one makes a `peer` line) */
static unsigned expiring_peers(const sw_mesh_uart_t *u)
{
    unsigned n = 0;
    uint32_t timeout = sw_mesh_config(u->mesh)->peer_timeout_ms;
    for (unsigned i = 0; i < sw_mesh_peer_total(u->mesh); i++) {
        const sw_peer_t *p = sw_mesh_peer_at(u->mesh, i);
        if (p != NULL && p->state == SW_PEER_ACTIVE && sw_mesh_peer_age_ms(u->mesh, p) + 1u >= timeout) {
            n++;
        }
    }
    return n;
}

void sw_mesh_uart_cycle(sw_mesh_uart_t *u)
{
    while (run_one_command(u)) {}
    lock(u);
    bool paused = u->paused;
    bool resumed = u->resumed;
    u->resumed = false;
    unlock(u);
    uint32_t now = sw_mesh_now_ms(u->mesh);
    if (resumed) {
        u->next_status_ms = now + SW_UART_STATUS_MS;
    }
    if (paused) {
        return;                                     /* no tick: nothing is announced, expired or sent during an OTA */
    }
    lock(u);
    unsigned room = evt_room(u);
    unlock(u);
    if (room < expiring_peers(u)) {
        u->st.tick_deferred++;                      /* the `peer lost` lines would not fit: try again in a moment */
    } else {
        sw_mesh_tick(u->mesh);
    }
    if ((int32_t)(now - u->next_status_ms) >= 0) {
        lock(u);
        room = evt_room(u);
        unlock(u);
        if (room >= 1) {                            /* otherwise it waits: a status is never dropped */
            u->next_status_ms = now + SW_UART_STATUS_MS;
            push_event(u, false, sw_fmt_status(u->out, EVT_CAP, u->mesh, u->st.uart_drops, effective_power(u), now, -1));
        }
    }
}

void sw_mesh_uart_radio_rx(sw_mesh_uart_t *u, const uint8_t src[SW_MAC_LEN], int8_t rssi, const uint8_t *buf, size_t len)
{
    lock(u);
    bool paused = u->paused;
    unsigned room = evt_room(u);
    if (paused) {
        u->st.paused_rx++;
    } else if (room < SW_UART_FRAME_RESERVE) {
        u->st.frames_refused++;
        u->st.uart_drops++;
    }
    unlock(u);
    if (paused || room < SW_UART_FRAME_RESERVE) {
        return;
    }
    sw_mesh_on_radio_rx(u->mesh, src, rssi, buf, len);
}
