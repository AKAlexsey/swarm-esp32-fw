#include "sw_peers.h"

#include <string.h>

#define SEQ_SPAN 0x10000u

static int32_t tdiff(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b);
}

void sw_peers_init(sw_peers_t *t)
{
    memset(t, 0, sizeof *t);
}

sw_peer_t *sw_peers_find(sw_peers_t *t, const uint8_t *mac)
{
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        if (t->e[i].used && sw_mac_equal(t->e[i].mac, mac)) {
            return &t->e[i];
        }
    }
    return NULL;
}

const sw_peer_t *sw_peers_lookup(const sw_peers_t *t, const uint8_t *mac)
{
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        if (t->e[i].used && sw_mac_equal(t->e[i].mac, mac)) {
            return &t->e[i];
        }
    }
    return NULL;
}

static void rssi_update(sw_peer_t *p, const sw_mesh_cfg_t *cfg, int8_t rssi, bool first)
{
    int32_t x = (int32_t)rssi * 8;
    if (first) {
        p->rssi_avg_q3 = (int16_t)x;
    } else {
        int32_t avg = p->rssi_avg_q3;
        avg += (x - avg) / (int32_t)(1u << cfg->rssi_smooth_shift);
        p->rssi_avg_q3 = (int16_t)avg;
    }
    int32_t q = p->rssi_avg_q3;
    int32_t r = (q >= 0 ? q + 4 : q - 4) / 8;      /* round half away from zero */
    p->rssi_avg = (int8_t)r;
    p->rssi_last = rssi;
}

static sw_seq_verdict_t seq_update(sw_peer_t *p, const sw_mesh_cfg_t *cfg, uint16_t seq)
{
    if (!p->has_seq) {
        p->has_seq = true;
        p->last_seq = seq;
        p->seq_bits = 1u;
        p->rx_stream++;
        return SW_SEQ_ACCEPT;
    }
    uint32_t d = (uint16_t)(seq - p->last_seq);
    if (d == 0) {
        p->seq_dups++;
        return SW_SEQ_DUP;
    }
    if (d <= cfg->seq_gap_max) {
        p->lost += d - 1;
        p->seq_bits = d >= 32 ? 1u : ((p->seq_bits << d) | 1u);
    } else if (cfg->seq_reorder_win > 0 && d >= SEQ_SPAN - cfg->seq_reorder_win) {
        uint32_t k = SEQ_SPAN - d;                 /* 1..seq_reorder_win frames behind the newest */
        if ((p->seq_bits & (1u << k)) != 0) {
            p->seq_dups++;                         /* seen before: a true duplicate */
            return SW_SEQ_DUP;
        }
        p->seq_bits |= 1u << k;                    /* it was counted lost when the newer frame jumped over it */
        if (p->lost > 0) {
            p->lost--;
        }
        p->rx_stream++;
        p->seq_old++;
        return SW_SEQ_OLD;
    } else {
        p->seq_resyncs++;
        p->seq_bits = 1u;
    }
    p->last_seq = seq;
    p->rx_stream++;
    return SW_SEQ_ACCEPT;
}

/* a LOST entry to reuse: the one silent for the longest time */
static sw_peer_t *oldest_lost(sw_peers_t *t, uint32_t now_ms)
{
    sw_peer_t *best = NULL;
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        sw_peer_t *p = &t->e[i];
        if (p->used && p->state == SW_PEER_LOST && (best == NULL || tdiff(now_ms, p->last_seen_ms) > tdiff(now_ms, best->last_seen_ms))) {
            best = p;
        }
    }
    return best;
}

bool sw_peers_rx(sw_peers_t *t, const sw_mesh_cfg_t *cfg, const uint8_t *mac, int8_t rssi, uint32_t now_ms,
                 bool in_stream, uint16_t seq, sw_peers_rx_t *out)
{
    sw_peer_t *p = sw_peers_find(t, mac);
    bool joined = false;
    bool revived = false;
    if (p != NULL && p->state == SW_PEER_LOST) {
        revived = true;                          /* heard again: a fresh start, like a new peer */
        joined = true;
    } else if (p == NULL) {
        for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
            if (!t->e[i].used) {
                p = &t->e[i];
                t->count++;
                break;
            }
        }
        if (p == NULL) {
            p = oldest_lost(t, now_ms);          /* reuse: count stays */
        }
        if (p == NULL) {
            t->full_drops++;
            out->peer = NULL;
            out->joined = false;
            out->revived = false;
            out->seq = SW_SEQ_NONE;
            return false;
        }
        joined = true;
    }
    if (joined) {
        memset(p, 0, sizeof *p);
        p->used = true;
        p->state = SW_PEER_ACTIVE;
        memcpy(p->mac, mac, SW_MAC_LEN);
        p->first_seen_ms = now_ms;
        t->active++;
    }
    p->last_seen_ms = now_ms;
    p->rx_frames++;
    rssi_update(p, cfg, rssi, joined);
    out->peer = p;
    out->joined = joined;
    out->revived = revived;
    out->seq = in_stream ? seq_update(p, cfg, seq) : SW_SEQ_NONE;
    return true;
}

bool sw_peers_set_id(sw_peer_t *p, const char *id, char *old_id)
{
    size_t n = 0;
    while (n < SW_ID_MAX && id[n] != '\0') {
        n++;
    }
    if (strlen(p->id) == n && memcmp(p->id, id, n) == 0) {
        return false;
    }
    if (old_id != NULL) {
        memcpy(old_id, p->id, SW_ID_MAX + 1);
    }
    memcpy(p->id, id, n);
    p->id[n] = '\0';
    return true;
}

const sw_peer_t *sw_peers_find_id(const sw_peers_t *t, const char *id, const uint8_t *except, bool active_only)
{
    if (id[0] == '\0') {
        return NULL;
    }
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        const sw_peer_t *p = &t->e[i];
        if (p->used && (!active_only || p->state == SW_PEER_ACTIVE) && strcmp(p->id, id) == 0 &&
            (except == NULL || !sw_mac_equal(p->mac, except))) {
            return p;
        }
    }
    return NULL;
}

unsigned sw_peers_drop_lost_id(sw_peers_t *t, const char *id, const uint8_t *except)
{
    unsigned n = 0;
    if (id[0] == '\0') {
        return 0;
    }
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        sw_peer_t *p = &t->e[i];
        if (p->used && p->state == SW_PEER_LOST && strcmp(p->id, id) == 0 && (except == NULL || !sw_mac_equal(p->mac, except))) {
            memset(p, 0, sizeof *p);
            t->count--;
            n++;
        }
    }
    return n;
}

const sw_peer_t *sw_peers_nth(const sw_peers_t *t, unsigned n)
{
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        if (t->e[i].used) {
            if (n == 0) {
                return &t->e[i];
            }
            n--;
        }
    }
    return NULL;
}

const uint8_t *sw_peers_lowest_mac(const sw_peers_t *t)
{
    const uint8_t *best = NULL;
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        if (t->e[i].used && t->e[i].state == SW_PEER_ACTIVE && (best == NULL || sw_mac_cmp(t->e[i].mac, best) < 0)) {
            best = t->e[i].mac;
        }
    }
    return best;
}

unsigned sw_peers_expire(sw_peers_t *t, uint32_t now_ms, uint32_t timeout_ms,
                         void (*on_leave)(void *ctx, const sw_peer_t *p), void *ctx)
{
    unsigned n = 0;
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        sw_peer_t *p = &t->e[i];
        if (p->used && p->state == SW_PEER_ACTIVE && tdiff(now_ms, p->last_seen_ms) > (int32_t)timeout_ms) {
            p->state = SW_PEER_LOST;
            t->active--;
            if (on_leave != NULL) {
                on_leave(ctx, p);
            }
            n++;
        }
    }
    return n;
}

bool sw_peers_tx_status(sw_peers_t *t, const uint8_t *mac, bool ok)
{
    sw_peer_t *p = sw_peers_find(t, mac);
    if (p == NULL) {
        return false;
    }
    if (ok) {
        p->tx_ok++;
    } else {
        p->tx_fail++;
    }
    return true;
}
