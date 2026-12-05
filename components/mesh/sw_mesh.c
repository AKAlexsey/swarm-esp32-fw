#include "sw_mesh.h"

#include <string.h>

static const uint8_t BCAST_MAC[SW_MAC_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static int32_t tdiff(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b);
}

static uint32_t now(const sw_mesh_t *m)
{
    return m->hal->now_ms(m->hctx);
}

static uint32_t state_period_ms(const sw_mesh_cfg_t *c)
{
    return (1000u + c->state_hz / 2u) / c->state_hz;   /* state_hz is validated to 1..10 */
}

/* the peer_state rate gate: at most state_hz STATEs per peer reach the sink (the period is rounded UP, so never more) */
static uint32_t gate_period_ms(const sw_mesh_cfg_t *c)
{
    return (1000u + c->state_hz - 1u) / c->state_hz;
}

static bool gate_open(const sw_mesh_t *m, const sw_peer_t *p, uint32_t t)
{
    return !p->state_has_last || tdiff(t, p->state_last_ms) >= (int32_t)gate_period_ms(&m->cfg);
}

static sw_state_hold_t *hold_of(sw_mesh_t *m, const sw_peer_t *p)
{
    return &m->hold[p - m->peers.e];
}

static void deliver_state(sw_mesh_t *m, sw_peer_t *p, uint16_t age, const uint8_t *blob, size_t len, int8_t rssi, uint32_t t)
{
    p->state_has_last = true;
    p->state_last_ms = t;
    if (m->sink != NULL && m->sink->on_state != NULL) {
        m->sink->on_state(m->sctx, p->mac, age, blob, len, rssi);
    }
}

/* a schedule slot at *next is due at `t`: advance it by one period, re-anchor if we are more than a period late */
static bool slot_due(uint32_t *next, uint32_t t, uint32_t period)
{
    if (tdiff(t, *next) < 0) {
        return false;
    }
    *next += period;
    if (tdiff(t, *next) >= 0) {
        *next = t + period;
    }
    return true;
}

static void refresh_candidate(sw_mesh_t *m, uint32_t t)
{
    sw_timebase_set_lowest_peer(&m->tb, sw_peers_lowest_mac(&m->peers), t);
}

bool sw_mesh_init(sw_mesh_t *m, const sw_mesh_cfg_t *cfg, const sw_mesh_hal_t *hal, void *hctx,
                  const sw_mesh_sink_t *sink, void *sctx)
{
    if (m == NULL || cfg == NULL || hal == NULL || hal->radio_send == NULL || hal->now_ms == NULL ||
        hal->own_mac == NULL || sw_mesh_cfg_validate(cfg) != SW_CFG_OK) {
        return false;
    }
    memset(m, 0, sizeof *m);
    m->hal = hal;
    m->hctx = hctx;
    m->sink = sink;
    m->sctx = sctx;
    m->cfg = *cfg;
    hal->own_mac(hctx, m->own);
    uint32_t t = now(m);
    sw_peers_init(&m->peers);
    sw_timebase_init(&m->tb, &m->cfg, m->own, t);
    sw_ranging_init(&m->ranging);
    m->next_announce_ms = t;
    m->next_state_ms = t;
    return true;
}

bool sw_mesh_set_config(sw_mesh_t *m, const sw_mesh_cfg_t *cfg)
{
    if (cfg == NULL || sw_mesh_cfg_validate(cfg) != SW_CFG_OK) {
        return false;
    }
    m->cfg = *cfg;
    sw_timebase_configure(&m->tb, &m->cfg);
    return true;
}

const sw_mesh_cfg_t *sw_mesh_config(const sw_mesh_t *m)
{
    return &m->cfg;
}

/* ------------------------------------------------------------------ duplicate-id reports */

/* The (MAC, id) pairs already reported through on_dup_id. A duplicate's frames are ignored, so it has no table entry
 * to hold a flag; this small ring does. The oldest pair is forgotten first (it would then be reported once more). */
static bool dup_seen(const sw_mesh_t *m, const uint8_t *mac, const char *id)
{
    for (unsigned i = 0; i < SW_CFG_DUP_TRACK; i++) {
        if (m->dup[i].used && sw_mac_equal(m->dup[i].mac, mac) && strcmp(m->dup[i].id, id) == 0) {
            return true;
        }
    }
    return false;
}

static void dup_add(sw_mesh_t *m, const uint8_t *mac, const char *id)
{
    sw_dup_t *d = &m->dup[m->dup_next];
    m->dup_next = (uint8_t)((m->dup_next + 1u) % SW_CFG_DUP_TRACK);
    d->used = true;
    memcpy(d->mac, mac, SW_MAC_LEN);
    strcpy(d->id, id);                 /* a valid id: at most SW_ID_MAX characters */
}

/* a frame from this MAC was accepted: it is no longer a duplicate of anybody */
static void dup_forget_mac(sw_mesh_t *m, const uint8_t *mac)
{
    for (unsigned i = 0; i < SW_CFG_DUP_TRACK; i++) {
        if (m->dup[i].used && sw_mac_equal(m->dup[i].mac, mac)) {
            m->dup[i].used = false;
        }
    }
}

/* ------------------------------------------------------------------ tx */

static bool tx_allowed(sw_mesh_t *m)
{
    if (m->cfg.tx_requires_id && m->id[0] == '\0') {
        m->cnt.tx_blocked_no_id++;
        return false;
    }
    return true;
}

/* ---- pending sends: every frame handed to the radio gets an entry, so the radio's send statuses (which come in send
 * order, one per frame, ours included) can be matched to the API sends that want a result ---- */

static void pend_remove(sw_mesh_t *m, unsigned i)
{
    m->pend_n--;
    memmove(&m->pend[i], &m->pend[i + 1], (m->pend_n - i) * sizeof m->pend[0]);
}

static void pend_report(sw_mesh_t *m, const sw_pend_t *e, bool ok)
{
    if (e->api && !e->expired && m->sink != NULL && m->sink->on_sent != NULL) {
        m->sink->on_sent(m->sctx, e->seq, e->unicast, ok, ok ? SW_SENT_NONE : SW_SENT_TX_FAIL);
    }
}

/* ESP-NOW statuses have only a destination, no application token. If one fails to arrive, later statuses for that
 * destination cannot safely identify their frame. Fail all its outstanding API sends and retain their FIFO markers;
 * refuse new frames there until every marker is drained by a callback. Other destinations keep working.
 *
 * A callback that never comes must not block its destination for ever (for the broadcast destination that would silence the
 * whole node): a marker still waiting SW_CFG_STATUS_LOST_MS after its frame was handed to the radio is removed and counted
 * (tx_status_lost). That is safe: at most one frame per destination is outstanding and nothing was sent to it while it was
 * blocked, so no later status can be attributed to the wrong frame; the status of the removed frame, should it still turn up,
 * finds no marker and only counts (tx_status_nomatch). The one case this cannot tell apart is a status delayed by more than
 * SW_CFG_STATUS_LOST_MS that arrives after the NEXT frame to the same destination was sent: the radio reports within
 * milliseconds, so that is a dead callback, not a late one. */
static void pend_expire(sw_mesh_t *m, uint32_t t)
{
    for (unsigned i = 0; i < m->pend_n; i++) {
        sw_pend_t *e = &m->pend[i];
        if (e->expired || tdiff(t, e->sent_ms) < (int32_t)SW_CFG_SENT_TIMEOUT_MS) {
            continue;
        }
        uint8_t dst[SW_MAC_LEN];
        memcpy(dst, e->dst, sizeof dst);
        for (unsigned j = 0; j < m->pend_n; j++) {
            sw_pend_t *p = &m->pend[j];
            if (!p->expired && sw_mac_equal(p->dst, dst)) {
                m->cnt.tx_status_timeout++;
                pend_report(m, p, false);
                p->expired = true;
            }
        }
    }
    for (unsigned i = 0; i < m->pend_n;) {               /* give up the callbacks that are not coming */
        if (m->pend[i].expired && tdiff(t, m->pend[i].sent_ms) >= (int32_t)SW_CFG_STATUS_LOST_MS) {
            m->cnt.tx_status_lost++;
            pend_remove(m, i);
        } else {
            i++;
        }
    }
}

static sw_mesh_err_t tx_frame(sw_mesh_t *m, const uint8_t *dst, sw_air_frame_t *f, bool api)
{
    memcpy(f->id, m->id, sizeof f->id);       /* air v2: every frame names its sender */
    int n = sw_air_encode(m->txbuf, sizeof m->txbuf, m->cfg.swarm_id, f);
    if (n <= 0) {
        return SW_MESH_E_ARG;     /* callers validate sizes first, so this means a programming error */
    }
    pend_expire(m, now(m));
    const uint8_t *target = dst != NULL ? dst : BCAST_MAC;
    for (unsigned i = 0; i < m->pend_n; i++) {
        if (sw_mac_equal(m->pend[i].dst, target)) {
            m->cnt.tx_pend_full++;
            return SW_MESH_E_QUEUE_FULL; /* only one frame per destination: a lost callback cannot shift the next ACK */
        }
    }
    if (m->pend_n >= SW_CFG_PENDING_MAX) {
        m->cnt.tx_pend_full++;    /* an untracked frame would shift every later status onto the wrong frame: do not send */
        return SW_MESH_E_QUEUE_FULL;
    }
    if (!m->hal->radio_send(m->hctx, dst, m->txbuf, (size_t)n)) {
        m->cnt.tx_radio_fail++;
        return SW_MESH_E_RADIO;
    }
    sw_pend_t *e = &m->pend[m->pend_n++];
    memcpy(e->dst, dst != NULL ? dst : BCAST_MAC, SW_MAC_LEN);
    e->sent_ms = now(m);
    e->seq = f->seq;
    e->api = api;
    e->unicast = dst != NULL;
    e->expired = false;
    return SW_MESH_OK;
}

static sw_mesh_err_t tx_announce(sw_mesh_t *m, uint32_t t)
{
    if (!tx_allowed(m)) {
        return SW_MESH_OK;
    }
    sw_air_frame_t f;
    memset(&f, 0, sizeof f);
    f.type = SW_AIR_ANNOUNCE;
    f.flags = sw_timebase_is_synced(&m->tb, t) ? SW_AIR_F_TIME_VALID : 0;
    f.seq = m->bseq;
    f.mesh_time_ms = sw_timebase_now(&m->tb, t);
    f.caps = sw_ranging_caps(&m->ranging);
    sw_mesh_err_t result = tx_frame(m, NULL, &f, false);
    if (result == SW_MESH_OK) {
        m->bseq++;
        m->cnt.tx_announce++;
    }
    return result;
}

static sw_mesh_err_t tx_state(sw_mesh_t *m, uint32_t t)
{
    if (!m->state_valid) {
        return SW_MESH_OK;                                         /* nothing to advertise */
    }
    int32_t age = tdiff(t, m->state_set_ms);
    if (age < 0 || (uint32_t)age > m->cfg.state_max_age_ms) {
        m->cnt.state_stale_skips++;                     /* the Pi went quiet: do not keep advertising old data */
        return SW_MESH_OK;
    }
    if (!tx_allowed(m)) {
        return SW_MESH_OK;
    }
    sw_air_frame_t f;
    memset(&f, 0, sizeof f);
    f.type = SW_AIR_STATE;
    f.seq = m->bseq;
    f.age_ms = (uint16_t)age;                           /* <= state_max_age_ms <= 60000: fits u16 */
    f.data = m->state;
    f.len = m->state_len;
    sw_mesh_err_t result = tx_frame(m, NULL, &f, false);
    if (result == SW_MESH_OK) {
        m->bseq++;
        m->cnt.tx_state++;
    }
    return result;
}

static void on_leave_cb(void *ctx, const sw_peer_t *p)
{
    sw_mesh_t *m = ctx;
    m->cnt.peer_leaves++;
    hold_of(m, p)->pending = false;                 /* a lost peer's held state is stale: never delivered */
    if (m->sink != NULL && m->sink->on_peer_leave != NULL) {
        m->sink->on_peer_leave(m->sctx, p);
    }
}

void sw_mesh_tick(sw_mesh_t *m)
{
    uint32_t t = now(m);

    pend_expire(m, t);
    if (sw_peers_expire(&m->peers, t, m->cfg.peer_timeout_ms, on_leave_cb, m) > 0) {
        refresh_candidate(m, t);
    }
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {         /* the gate opened for a held STATE: deliver the newest one */
        sw_peer_t *p = &m->peers.e[i];
        sw_state_hold_t *h = &m->hold[i];
        if (h->pending && p->used && p->state == SW_PEER_ACTIVE && gate_open(m, p, t)) {
            uint32_t held = (uint32_t)tdiff(t, h->rx_ms);
            uint32_t age = h->age_ms + held;
            h->pending = false;
            deliver_state(m, p, age > 0xFFFFu ? 0xFFFFu : (uint16_t)age, h->data, h->len, h->rssi, t);
        }
    }
    sw_timebase_tick(&m->tb, t);
    sw_ranging_tick(&m->ranging, sw_timebase_now(&m->tb, t));

    uint32_t due = m->next_announce_ms;
    if (slot_due(&m->next_announce_ms, t, m->cfg.announce_ms) && tx_announce(m, t) == SW_MESH_E_QUEUE_FULL) {
        m->next_announce_ms = due; /* retry at the next tick, preserving the original cadence */
    }
    due = m->next_state_ms;
    if (slot_due(&m->next_state_ms, t, state_period_ms(&m->cfg)) && tx_state(m, t) == SW_MESH_E_QUEUE_FULL) {
        m->next_state_ms = due;
    }
}

/* ------------------------------------------------------------------ rx */

void sw_mesh_on_radio_rx(sw_mesh_t *m, const uint8_t src[SW_MAC_LEN], int8_t rssi, const uint8_t *buf, size_t len)
{
    if (src == NULL) {
        return;
    }
    if (sw_mac_equal(src, m->own)) {
        m->cnt.rx_own++;
        return;
    }
    sw_air_frame_t f;
    switch (sw_air_decode(buf, len, m->cfg.swarm_id, &f)) {
    case SW_AIR_OK:        break;
    case SW_AIR_E_SHORT:
    case SW_AIR_E_LONG:    m->cnt.rx_bad_len++; return;
    case SW_AIR_E_SWARM:   m->cnt.rx_bad_swarm++; return;
    case SW_AIR_E_VERSION: m->cnt.rx_bad_version++; return;
    case SW_AIR_E_TYPE:    m->cnt.rx_bad_type++; return;
    case SW_AIR_E_ID:      m->cnt.rx_bad_id++; return;
    default:               m->cnt.rx_bad_payload++; return;
    }

    uint32_t t = now(m);

    /* Identity (contract 8.3). A frame from another MAC that carries the id of an ACTIVE peer, or our own id, is ignored
     * (no join, no delivery) and reported once per (MAC, id). A lost peer's id is free to take over: the new MAC is a board
     * swap, and the lost entry is forgotten. */
    if (f.id[0] != '\0') {
        bool ours = m->id[0] != '\0' && strcmp(f.id, m->id) == 0;
        if (ours || sw_peers_find_id(&m->peers, f.id, src, true) != NULL) {
            m->cnt.rx_dup_id++;                      /* the counter counts every frame; the sink hears it once */
            if (!dup_seen(m, src, f.id)) {
                dup_add(m, src, f.id);
                if (m->sink != NULL && m->sink->on_dup_id != NULL) {
                    m->sink->on_dup_id(m->sctx, src, f.id);
                }
            }
            return;
        }
        /* New/revived MACs have no sequence history: free the matching lost slot before allocation. An active
         * MAC must first pass sequence checks, or an ignored old packet could erase somebody's lost history. */
        const sw_peer_t *known = sw_peers_lookup(&m->peers, src);
        if (known == NULL || known->state == SW_PEER_LOST) {
            sw_peers_drop_lost_id(&m->peers, f.id, src);
        }
    }
    dup_forget_mac(m, src);

    sw_peers_rx_t r;
    if (!sw_peers_rx(&m->peers, &m->cfg, src, rssi, t, sw_air_in_stream(f.type, f.flags), f.seq, &r)) {
        m->cnt.rx_peers_full++;
        return;
    }
    m->cnt.rx_ok++;
    sw_peer_t *p = r.peer;

    if (r.seq == SW_SEQ_DUP) {
        m->cnt.rx_seq_dup++;
        return;                                      /* a repeated frame: already handled, do not deliver twice */
    }
    /* A frame that arrives late (reordered) was already counted by the peer table. Stale data must not overwrite
     * newer data, so only an opaque broadcast MSG is still delivered; ANNOUNCE and STATE are dropped. */
    if (r.seq == SW_SEQ_OLD) {
        m->cnt.rx_seq_old++;
        if (f.type != SW_AIR_MSG || strcmp(p->id, f.id) != 0) {
            return; /* a delayed message from an old identity must not roll the current identity back */
        }
    }

    sw_peers_drop_lost_id(&m->peers, f.id, src);
    if (r.joined) {
        hold_of(m, p)->pending = false;
        sw_peers_set_id(p, f.id, NULL);              /* it joins with the id its frame carries */
        m->cnt.peer_joins++;
        refresh_candidate(m, t);
        if (m->sink != NULL && m->sink->on_peer_join != NULL) {
            m->sink->on_peer_join(m->sctx, p);
        }
    } else {
        char old[SW_ID_MAX + 1];
        if (sw_peers_set_id(p, f.id, old)) {
            hold_of(m, p)->pending = false; /* a held payload belongs to the identity that sent it */
            m->cnt.peer_id_changes++;
            if (m->sink != NULL && m->sink->on_peer_id != NULL) {
                m->sink->on_peer_id(m->sctx, p, old);
            }
        }
    }

    switch (f.type) {
    case SW_AIR_ANNOUNCE:
        sw_timebase_on_announce(&m->tb, src, f.mesh_time_ms, (f.flags & SW_AIR_F_TIME_VALID) != 0, t);
        break;
    case SW_AIR_STATE: {
        sw_state_hold_t *h = hold_of(m, p);
        if (gate_open(m, p, t)) {
            h->pending = false;                      /* a newer state supersedes a held one */
            deliver_state(m, p, f.age_ms, f.data, f.len, rssi, t);
        } else {                                     /* inside the gate: keep only the newest */
            if (h->pending) {
                m->cnt.rx_state_replaced++;
            }
            m->cnt.rx_state_held++;
            h->pending = true;
            h->len = (uint16_t)f.len;                /* <= SW_AIR_STATE_MAX: the decoder enforces it */
            h->age_ms = f.age_ms;
            h->rssi = rssi;
            h->rx_ms = t;
            memcpy(h->data, f.data, f.len);
        }
        break;
    }
    case SW_AIR_MSG:
        if (m->sink != NULL && m->sink->on_msg != NULL) {
            m->sink->on_msg(m->sctx, src, (f.flags & SW_AIR_F_UNICAST) != 0, f.seq, f.data, f.len, rssi);
        }
        break;
    default:   /* reserved ranging block */
        sw_ranging_on_frame(&m->ranging, f.type, src, f.data, f.len);
        break;
    }
}

void sw_mesh_on_send_status(sw_mesh_t *m, const uint8_t dst[SW_MAC_LEN], bool ok)
{
    if (dst == NULL) {
        return;
    }
    pend_expire(m, now(m));  /* a late ACK must not turn a timed-out API send into success */
    bool bcast = sw_mac_equal(dst, BCAST_MAC);
    /* the counters, by destination (a late status after a timeout still counts) */
    if (bcast) {
        if (ok) {
            m->cnt.tx_status_bcast_ok++;
        } else {
            m->cnt.tx_status_bcast_fail++;
        }
    } else if (!sw_peers_tx_status(&m->peers, dst, ok)) {
        m->cnt.tx_status_unknown++;
    } else if (ok) {
        m->cnt.tx_status_uni_ok++;
    } else {
        m->cnt.tx_status_uni_fail++;
    }
    /* the oldest frame still waiting for this destination is the one the radio reports on */
    for (unsigned i = 0; i < m->pend_n; i++) {
        if (sw_mac_equal(m->pend[i].dst, dst)) {
            sw_pend_t e = m->pend[i];
            pend_remove(m, i);
            pend_report(m, &e, ok);
            return;
        }
    }
    m->cnt.tx_status_nomatch++;
}

/* ------------------------------------------------------------------ API */

bool sw_mesh_set_id(sw_mesh_t *m, const char *id)
{
    if (id == NULL || !sw_air_id_valid(id)) {
        return false;
    }
    if (strcmp(m->id, id) != 0) {
        memset(m->dup, 0, sizeof m->dup);           /* our id is one side of every duplicate verdict: judge afresh */
    }
    strcpy(m->id, id);     /* length checked by sw_air_id_valid: at most SW_ID_MAX characters */
    return true;
}

const char *sw_mesh_get_id(const sw_mesh_t *m)
{
    return m->id;
}

sw_mesh_err_t sw_mesh_set_state(sw_mesh_t *m, const uint8_t *blob, size_t len)
{
    if (len > 0 && blob == NULL) {
        return SW_MESH_E_ARG;
    }
    if (len > SW_AIR_STATE_MAX) {
        return SW_MESH_E_TOO_BIG;
    }
    if (!tx_allowed(m)) {
        return SW_MESH_E_NO_ID;                     /* contract 8.3: no id, no mesh traffic and no state to keep */
    }
    if (len == 0) {
        m->state_valid = false;
        m->state_len = 0;
        return SW_MESH_OK;
    }
    memcpy(m->state, blob, len);
    m->state_len = (uint16_t)len;
    m->state_valid = true;
    m->state_set_ms = now(m);
    return SW_MESH_OK;
}

bool sw_mesh_state_fresh(const sw_mesh_t *m)
{
    if (!m->state_valid) {
        return false;
    }
    int32_t age = tdiff(now(m), m->state_set_ms);
    return age >= 0 && (uint32_t)age <= m->cfg.state_max_age_ms;
}

sw_mesh_err_t sw_mesh_send(sw_mesh_t *m, const uint8_t dst[SW_MAC_LEN], const uint8_t *payload, size_t len, uint16_t *seq_out)
{
    if (dst == NULL || (len > 0 && payload == NULL)) {
        return SW_MESH_E_ARG;
    }
    if (len > SW_AIR_PAYLOAD_MAX) {
        return SW_MESH_E_TOO_BIG;
    }
    if (!tx_allowed(m)) {
        return SW_MESH_E_NO_ID;
    }
    const sw_peer_t *peer = sw_peers_lookup(&m->peers, dst);
    if (peer == NULL || peer->state != SW_PEER_ACTIVE) {
        return SW_MESH_E_NO_PEER;                   /* unknown, or lost (it stays in the table, but nobody answers) */
    }
    sw_air_frame_t f;
    memset(&f, 0, sizeof f);
    f.type = SW_AIR_MSG;
    f.flags = SW_AIR_F_UNICAST;
    f.seq = m->useq;
    f.data = payload;
    f.len = len;
    sw_mesh_err_t e = tx_frame(m, dst, &f, true);
    if (e != SW_MESH_OK) {
        return e;
    }
    if (seq_out != NULL) {
        *seq_out = m->useq;
    }
    m->useq++;
    m->cnt.tx_msg_uni++;
    return SW_MESH_OK;
}

sw_mesh_err_t sw_mesh_broadcast(sw_mesh_t *m, const uint8_t *payload, size_t len, uint16_t *seq_out)
{
    if (len > 0 && payload == NULL) {
        return SW_MESH_E_ARG;
    }
    if (len > SW_AIR_PAYLOAD_MAX) {
        return SW_MESH_E_TOO_BIG;
    }
    if (!tx_allowed(m)) {
        return SW_MESH_E_NO_ID;
    }
    sw_air_frame_t f;
    memset(&f, 0, sizeof f);
    f.type = SW_AIR_MSG;
    f.seq = m->bseq;
    f.data = payload;
    f.len = len;
    sw_mesh_err_t e = tx_frame(m, NULL, &f, true);
    if (e != SW_MESH_OK) {
        return e;
    }
    if (seq_out != NULL) {
        *seq_out = m->bseq;
    }
    m->bseq++;
    m->cnt.tx_msg_bcast++;
    return SW_MESH_OK;
}

uint16_t sw_mesh_next_seq(const sw_mesh_t *m, bool unicast)
{
    return unicast ? m->useq : m->bseq;
}

unsigned sw_mesh_peer_total(const sw_mesh_t *m)
{
    return m->peers.count;
}

unsigned sw_mesh_peer_active_count(const sw_mesh_t *m)
{
    return m->peers.active;
}

const sw_peer_t *sw_mesh_peer_at(const sw_mesh_t *m, unsigned n)
{
    return sw_peers_nth(&m->peers, n);
}

const sw_peer_t *sw_mesh_peer_find(const sw_mesh_t *m, const uint8_t mac[SW_MAC_LEN])
{
    return sw_peers_lookup(&m->peers, mac);
}

const sw_peer_t *sw_mesh_peer_find_id(const sw_mesh_t *m, const char *id)
{
    return sw_peers_find_id(&m->peers, id, NULL, true);
}

uint32_t sw_mesh_peer_age_ms(const sw_mesh_t *m, const sw_peer_t *p)
{
    int32_t age = tdiff(now(m), p->last_seen_ms);
    return age < 0 ? 0u : (uint32_t)age;
}

const sw_mesh_counters_t *sw_mesh_counters(const sw_mesh_t *m)
{
    return &m->cnt;
}

void sw_mesh_counters_clear(sw_mesh_t *m)
{
    memset(&m->cnt, 0, sizeof m->cnt);
}

uint32_t sw_mesh_now_ms(const sw_mesh_t *m)
{
    return now(m);
}

uint32_t sw_mesh_time_now(const sw_mesh_t *m)
{
    return sw_timebase_now(&m->tb, now(m));
}

int32_t sw_mesh_time_offset_ms(const sw_mesh_t *m)
{
    return m->tb.offset;
}

bool sw_mesh_time_synced(const sw_mesh_t *m)
{
    return sw_timebase_is_synced(&m->tb, now(m));
}

const uint8_t *sw_mesh_time_reference(const sw_mesh_t *m)
{
    return sw_timebase_reference_mac(&m->tb);
}

const sw_ranging_t *sw_mesh_ranging(const sw_mesh_t *m)
{
    return &m->ranging;
}
