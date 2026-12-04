#include "mesh_sim.h"

#include "mesh_cfg_f1.h"

#include <string.h>

static const uint8_t BCAST[SW_MAC_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint32_t sim_rand(sim_air_t *a)
{
    uint32_t x = a->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    a->rng = x;
    return x;
}

uint32_t sim_local(const sim_air_t *a, int i)
{
    return a->t + a->node[i].clock_off;
}

int sim_index_of(const sim_air_t *a, const uint8_t *mac)
{
    for (int i = 0; i < a->n; i++) {
        if (sw_mac_equal(a->node[i].mac, mac)) {
            return i;
        }
    }
    return -1;
}

static void log_ev(sim_node_t *n, sim_ev_kind_t k, const uint8_t *mac, const char *id, bool uni, size_t len, uint16_t age)
{
    if (n->nev >= SIM_EVENTS) {
        return;
    }
    sim_event_t *e = &n->ev[n->nev++];
    memset(e, 0, sizeof *e);
    e->kind = k;
    e->at = n->air->t;
    memcpy(e->mac, mac, SW_MAC_LEN);
    if (id != NULL) {
        strncpy(e->id, id, SW_ID_MAX);
    }
    e->unicast = uni;
    e->len = len;
    e->age_ms = age;
}

/* ---- sink ---- */
static void s_join(void *c, const sw_peer_t *p)
{
    sim_node_t *n = c;
    n->joins++;
    log_ev(n, EV_JOIN, p->mac, p->id, false, 0, 0);
}
static void s_leave(void *c, const sw_peer_t *p)
{
    sim_node_t *n = c;
    n->leaves++;
    log_ev(n, EV_LEAVE, p->mac, p->id, false, 0, 0);
}
static void s_id(void *c, const sw_peer_t *p, const char *old)
{
    (void)old;
    sim_node_t *n = c;
    n->id_changes++;
    log_ev(n, EV_ID, p->mac, p->id, false, 0, 0);
}
static void s_msg(void *c, const uint8_t *src, bool uni, uint16_t seq, const uint8_t *pl, size_t len, int8_t rssi)
{
    (void)seq;
    (void)rssi;
    sim_node_t *n = c;
    if (uni) {
        n->msgs_uni++;
    } else {
        n->msgs_bcast++;
    }
    int from = sim_index_of(n->air, src);
    if (from >= 0) {
        n->msgs_from[from]++;
    }
    memcpy(n->last_msg, pl, len);
    n->last_msg_len = len;
    log_ev(n, EV_MSG, src, NULL, uni, len, 0);
}
static void s_state(void *c, const uint8_t *src, uint16_t age, const uint8_t *blob, size_t len, int8_t rssi)
{
    (void)rssi;
    sim_node_t *n = c;
    n->states++;
    int from = sim_index_of(n->air, src);
    if (from >= 0) {
        n->states_from[from]++;
    }
    memcpy(n->last_state, blob, len);
    n->last_state_len = len;
    n->last_state_age = age;
    log_ev(n, EV_STATE, src, NULL, false, len, age);
}
static void s_dup(void *c, const uint8_t *src, const char *id)
{
    sim_node_t *n = c;
    n->dup_ids++;
    log_ev(n, EV_DUP_ID, src, id, false, 0, 0);
}
static void s_sent(void *c, uint16_t seq, bool uni, bool ok, sw_sent_reason_t reason)
{
    sim_node_t *n = c;
    if (ok) {
        n->sent_ok++;
    } else {
        n->sent_fail++;
    }
    n->last_sent_seq = seq;
    n->last_sent_uni = uni;
    n->last_sent_reason = reason;
}
static const sw_mesh_sink_t SINK = {s_join, s_leave, s_id, s_msg, s_state, s_dup, s_sent};

/* ---- HAL ---- */
static bool h_send(void *c, const uint8_t *dst, const uint8_t *buf, size_t len)
{
    sim_node_t *n = c;
    sim_air_t *a = n->air;
    a->sent_frames++;
    bool unicast = dst != NULL && !sw_mac_equal(dst, BCAST);
    int target = unicast ? sim_index_of(a, dst) : -2;
    bool any_ok = false;
    for (int j = 0; j < a->n; j++) {
        if (j == n->idx || (unicast && j != target)) {
            continue;
        }
        unsigned loss = a->link_set[n->idx][j] ? a->link_loss[n->idx][j] : a->loss_pct;
        bool lost = a->node[j].down || (sim_rand(a) % 100u) < loss;
        if (lost) {
            a->dropped_frames++;
            continue;
        }
        if (a->nq >= SIM_MAX_INFLIGHT) {
            return false;
        }
        sim_flight_t *f = &a->q[a->nq++];
        memset(f, 0, offsetof(sim_flight_t, data));
        f->at = a->t + a->delay_ms + (a->jitter_ms ? sim_rand(a) % (a->jitter_ms + 1u) : 0u);
        f->from = n->idx;
        f->to = j;
        f->len = (uint16_t)len;
        memcpy(f->data, buf, len);
        any_ok = true;
    }
    if (!a->drop_status[n->idx]) {    /* every transmitted frame gets a status, broadcasts included */
        if (a->nq >= SIM_MAX_INFLIGHT) {
            return false;
        }
        sim_flight_t *f = &a->q[a->nq++];
        memset(f, 0, offsetof(sim_flight_t, data));
        f->at = a->t + a->delay_ms + 1u;
        f->from = n->idx;
        f->to = target;
        f->status_only = true;
        f->status_ok = !unicast || any_ok;
    }
    return true;
}
static uint32_t h_now(void *c)
{
    sim_node_t *n = c;
    return sim_local(n->air, n->idx);
}
static void h_mac(void *c, uint8_t out[SW_MAC_LEN])
{
    sim_node_t *n = c;
    memcpy(out, n->mac, SW_MAC_LEN);
}
static const sw_mesh_hal_t HAL = {h_send, h_now, h_mac};

void sim_init(sim_air_t *a, int n, uint32_t seed)
{
    memset(a, 0, sizeof *a);
    a->n = n;
    a->rng = seed ? seed : 1u;
    a->t = 1000;
    a->delay_ms = 2;
    a->jitter_ms = 2;
    cfg_f1(&a->cfg);
    for (int i = 0; i < n; i++) {
        a->node[i].air = a;
        a->node[i].idx = i;
        uint8_t mac[SW_MAC_LEN] = {0x02, 0x00, 0x00, 0x00, 0x00, (uint8_t)(0x10 + i)};
        memcpy(a->node[i].mac, mac, SW_MAC_LEN);
    }
}

void sim_boot_node(sim_air_t *a, int i)
{
    sim_node_t *n = &a->node[i];
    sim_node_t keep = *n;
    memset(n, 0, sizeof *n);
    n->air = a;
    n->idx = i;
    memcpy(n->mac, keep.mac, SW_MAC_LEN);
    n->clock_off = keep.clock_off;
    n->down = false;
    sw_mesh_init(&n->m, &a->cfg, &HAL, n, &SINK, n);
}

void sim_boot_all(sim_air_t *a)
{
    for (int i = 0; i < a->n; i++) {
        sim_boot_node(a, i);
    }
}

void sim_set_ids(sim_air_t *a)
{
    for (int i = 0; i < a->n; i++) {
        char id[SW_ID_MAX + 1];
        id[0] = 'D'; id[1] = 'R'; id[2] = 'O'; id[3] = 'N'; id[4] = 'E'; id[5] = '_';
        id[6] = (char)('1' + i);
        id[7] = '\0';
        sw_mesh_set_id(&a->node[i].m, id);
    }
}

static void deliver(sim_air_t *a, sim_flight_t *f)
{
    if (f->status_only) {
        sim_node_t *from = &a->node[f->from];
        if (!from->down) {
            sw_mesh_on_send_status(&from->m, f->to >= 0 ? a->node[f->to].mac : BCAST, f->status_ok);
        }
        return;
    }
    sim_node_t *to = &a->node[f->to];
    if (to->down) {
        return;
    }
    a->delivered_frames++;
    int8_t rssi = (int8_t)(-50 - 4 * (f->from > f->to ? f->from - f->to : f->to - f->from));
    sw_mesh_on_radio_rx(&to->m, a->node[f->from].mac, rssi, f->data, f->len);
}

static void sim_step(sim_air_t *a, uint32_t step_ms)
{
    a->t += step_ms;
    /* deliver everything due, oldest first (stable for equal times) */
    for (;;) {
        int best = -1;
        for (int k = 0; k < a->nq; k++) {
            if ((int32_t)(a->t - a->q[k].at) >= 0 && (best < 0 || a->q[k].at < a->q[best].at)) {
                best = k;
            }
        }
        if (best < 0) {
            break;
        }
        sim_flight_t f = a->q[best];
        memmove(&a->q[best], &a->q[best + 1], (size_t)(a->nq - best - 1) * sizeof a->q[0]);   /* keeps FIFO order */
        a->nq--;
        deliver(a, &f);
    }
    for (int i = 0; i < a->n; i++) {
        if (!a->node[i].down) {
            sw_mesh_tick(&a->node[i].m);
        }
    }
}

void sim_run(sim_air_t *a, uint32_t ms, uint32_t step_ms)
{
    for (uint32_t done = 0; done < ms; done += step_ms) {
        sim_step(a, step_ms);
    }
}

void sim_run_feeding(sim_air_t *a, uint32_t ms, uint32_t step_ms, int feeder, uint32_t every_ms)
{
    uint8_t blob[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    for (uint32_t done = 0; done < ms; done += step_ms) {
        if (every_ms && (a->t % every_ms) < step_ms && !a->node[feeder].down) {
            blob[0]++;
            sw_mesh_set_state(&a->node[feeder].m, blob, sizeof blob);
        }
        sim_step(a, step_ms);
    }
}
