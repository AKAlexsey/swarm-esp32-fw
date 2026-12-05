/* sw_mesh: one engine against a fake HAL (frame capture, manual clock). The multi-node scenarios are in test_mesh_sim.c. */
#include <stdio.h>
#include <string.h>

#include "sw_mesh.h"
#include "mesh_cfg_f1.h"
#include "t.h"

#define SW 0x5357

typedef struct {
    uint32_t now;
    uint8_t  mac[SW_MAC_LEN];
    bool     send_ok;
    int      nsent;
    uint8_t  last_dst[SW_MAC_LEN];
    bool     last_bcast;
    uint8_t  last[SW_AIR_FRAME_MAX];
    size_t   last_len;
    /* sink */
    int      joins, leaves, ids, msgs, states, dups;
    int      sent_results;
    uint16_t sent_seq;
    bool     sent_uni, sent_ok;
    sw_sent_reason_t sent_reason;
    char     last_old_id[SW_ID_MAX + 1];
    char     last_id[SW_ID_MAX + 1];
    bool     last_uni;
    uint16_t last_seq, last_age;
    uint8_t  last_b0;
    size_t   last_plen;
    int8_t   last_rssi;
    uint8_t  last_src[SW_MAC_LEN];
    uint8_t  last_dup_src[SW_MAC_LEN];
} fk_t;

static bool f_send(void *c, const uint8_t *dst, const uint8_t *buf, size_t len)
{
    fk_t *f = c;
    if (!f->send_ok) {
        return false;
    }
    f->nsent++;
    f->last_bcast = dst == NULL;
    if (dst != NULL) {
        memcpy(f->last_dst, dst, SW_MAC_LEN);
    }
    memcpy(f->last, buf, len);
    f->last_len = len;
    return true;
}
static uint32_t f_now(void *c) { return ((fk_t *)c)->now; }
static void f_mac(void *c, uint8_t *out) { memcpy(out, ((fk_t *)c)->mac, SW_MAC_LEN); }
static const sw_mesh_hal_t FHAL = {f_send, f_now, f_mac};

static void k_join(void *c, const sw_peer_t *p) { fk_t *f = c; f->joins++; strcpy(f->last_id, p->id); }
static void k_leave(void *c, const sw_peer_t *p) { fk_t *f = c; f->leaves++; strcpy(f->last_id, p->id); }
static void k_id(void *c, const sw_peer_t *p, const char *old) { fk_t *f = c; f->ids++; strcpy(f->last_id, p->id); strcpy(f->last_old_id, old); }
static void k_msg(void *c, const uint8_t *src, bool uni, uint16_t seq, const uint8_t *pl, size_t len, int8_t rssi)
{
    (void)pl;
    fk_t *f = c;
    f->msgs++;
    f->last_uni = uni;
    f->last_seq = seq;
    f->last_plen = len;
    f->last_rssi = rssi;
    memcpy(f->last_src, src, SW_MAC_LEN);
}
static void k_state(void *c, const uint8_t *src, uint16_t age, const uint8_t *blob, size_t len, int8_t rssi)
{
    fk_t *f = c;
    f->states++;
    f->last_b0 = len > 0 ? blob[0] : 0;
    f->last_age = age;
    f->last_plen = len;
    f->last_rssi = rssi;
    memcpy(f->last_src, src, SW_MAC_LEN);
}
static void k_dup(void *c, const uint8_t *src, const char *id) { fk_t *f = c; f->dups++; strcpy(f->last_id, id); memcpy(f->last_dup_src, src, SW_MAC_LEN); }
static void k_sent(void *c, uint16_t seq, bool uni, bool ok, sw_sent_reason_t reason)
{
    fk_t *f = c;
    f->sent_results++;
    f->sent_seq = seq;
    f->sent_uni = uni;
    f->sent_ok = ok;
    f->sent_reason = reason;
}
static const sw_mesh_sink_t FSINK = {k_join, k_leave, k_id, k_msg, k_state, k_dup, k_sent};

static void fk_start(fk_t *f, sw_mesh_t *m, const sw_mesh_cfg_t *cfg)
{
    memset(f, 0, sizeof *f);
    f->send_ok = true;
    f->now = 100000;
    uint8_t mac[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x50};
    memcpy(f->mac, mac, SW_MAC_LEN);
    CHECK(sw_mesh_init(m, cfg, &FHAL, f, &FSINK, f));
}

static const uint8_t PEER_A[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x11};
static const uint8_t PEER_B[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x12};

static size_t mk(uint8_t *buf, uint8_t type, uint8_t flags, uint16_t seq, const char *id, uint32_t mtime, const uint8_t *pl, size_t n)
{
    sw_air_frame_t f;
    memset(&f, 0, sizeof f);
    f.type = type;
    f.flags = flags;
    f.seq = seq;
    f.mesh_time_ms = mtime;
    if (id != NULL) {
        strcpy(f.id, id);
    }
    f.data = pl;
    f.len = n;
    int r = sw_air_encode(buf, SW_AIR_FRAME_MAX, SW, &f);
    return r > 0 ? (size_t)r : 0;
}

/* Most tests model a working radio; result/timeout tests below call the engine tick directly. */
static void fk_tick(fk_t *f, sw_mesh_t *m)
{
    (void)f;
    for (unsigned pass = 0; pass < 2; pass++) {
        while (m->pend_n > 0) {
            uint8_t dst[SW_MAC_LEN];
            memcpy(dst, m->pend[0].dst, sizeof dst);
            sw_mesh_on_send_status(m, dst, true);
        }
        sw_mesh_tick(m);
    }
    while (m->pend_n > 0) {
        uint8_t dst[SW_MAC_LEN];
        memcpy(dst, m->pend[0].dst, sizeof dst);
        sw_mesh_on_send_status(m, dst, true);
    }
}

static void run_ticks(fk_t *f, sw_mesh_t *m, uint32_t ms, uint32_t step)
{
    for (uint32_t i = 0; i < ms; i += step) {
        f->now += step;
        fk_tick(f, m);
    }
}

static void test_cfg(void)
{
    sw_mesh_cfg_t c;
    sw_mesh_cfg_default(&c);
    /* the documented defaults */
    CHECK_INT(c.channel, 1);
    CHECK_INT(c.tx_power_dbm, 8);
    CHECK_INT(c.swarm_id, 0x5357);
    CHECK_INT(c.announce_ms, 1000);
    CHECK_INT(c.peer_timeout_ms, 3000);
    CHECK_INT(c.state_hz, 5);
    CHECK_INT(c.state_max_age_ms, 500);
    CHECK_INT(sw_mesh_cfg_validate(&c), SW_CFG_OK);

#define BAD(field, val, err) do { sw_mesh_cfg_t x = c; x.field = (val); CHECK_INT(sw_mesh_cfg_validate(&x), err); } while (0)
#define GOOD(field, val)     do { sw_mesh_cfg_t x = c; x.field = (val); CHECK_INT(sw_mesh_cfg_validate(&x), SW_CFG_OK); } while (0)
    BAD(channel, 0, SW_CFG_E_CHANNEL);   BAD(channel, 14, SW_CFG_E_CHANNEL);   GOOD(channel, 1);   GOOD(channel, 13);
    /* the ranges of contract 8.1: each edge, and the value just outside it */
    BAD(tx_power_dbm, 1, SW_CFG_E_TX_POWER); BAD(tx_power_dbm, 21, SW_CFG_E_TX_POWER); GOOD(tx_power_dbm, 2); GOOD(tx_power_dbm, 20);
    BAD(announce_ms, 199, SW_CFG_E_ANNOUNCE); BAD(announce_ms, 5001, SW_CFG_E_ANNOUNCE); GOOD(announce_ms, 200);
    GOOD(announce_ms, 1500);                              /* 2 x 1500 = the default timeout: still allowed */
    c.announce_ms = 200;                                  /* so the 2 x announce cross-check does not interfere */
    BAD(peer_timeout_ms, 999, SW_CFG_E_TIMEOUT); BAD(peer_timeout_ms, 10001, SW_CFG_E_TIMEOUT);
    GOOD(peer_timeout_ms, 1000); GOOD(peer_timeout_ms, 10000);
    c.announce_ms = SW_CFG_ANNOUNCE_MS_DEF;
    BAD(state_hz, 0, SW_CFG_E_STATE_HZ); BAD(state_hz, 11, SW_CFG_E_STATE_HZ); GOOD(state_hz, 1); GOOD(state_hz, 10);
    BAD(state_max_age_ms, 99, SW_CFG_E_STATE_AGE); BAD(state_max_age_ms, 5001, SW_CFG_E_STATE_AGE);
    GOOD(state_max_age_ms, 100); GOOD(state_max_age_ms, 5000);
    BAD(rssi_smooth_shift, 7, SW_CFG_E_RSSI_SHIFT); GOOD(rssi_smooth_shift, 0); GOOD(rssi_smooth_shift, 6);
    BAD(seq_gap_max, 0, SW_CFG_E_SEQ_GAP); BAD(seq_gap_max, 0x8000, SW_CFG_E_SEQ_GAP); GOOD(seq_gap_max, 0x7FFF);
    BAD(seq_reorder_win, 32, SW_CFG_E_SEQ_WIN); GOOD(seq_reorder_win, 0); GOOD(seq_reorder_win, 31);
    BAD(timebase_hold_ms, 60001, SW_CFG_E_TB_HOLD); GOOD(timebase_hold_ms, 0);
    BAD(timebase_jump_ms, 0, SW_CFG_E_TB_JUMP); BAD(timebase_jump_ms, 60001, SW_CFG_E_TB_JUMP);
    BAD(timebase_smooth_shift, 7, SW_CFG_E_TB_SHIFT); GOOD(timebase_smooth_shift, 0);
    GOOD(swarm_id, 0);
    GOOD(swarm_id, 0xFFFF);
    /* each value is in range, but a timeout under 2 announce periods makes peers flap: its own error (open point Q2) */
    {
        sw_mesh_cfg_t x = c;
        x.announce_ms = 1000;
        x.peer_timeout_ms = 1999;
        CHECK_INT(sw_mesh_cfg_validate(&x), SW_CFG_E_TIMEOUT_VS_ANNOUNCE);
        x.peer_timeout_ms = 2000;
        CHECK_INT(sw_mesh_cfg_validate(&x), SW_CFG_OK);
        x.announce_ms = 5000;
        x.peer_timeout_ms = 3000;
        CHECK_INT(sw_mesh_cfg_validate(&x), SW_CFG_E_TIMEOUT_VS_ANNOUNCE);
        x.peer_timeout_ms = 999;                          /* out of range wins over the cross-check */
        CHECK_INT(sw_mesh_cfg_validate(&x), SW_CFG_E_TIMEOUT);
    }

    /* init refuses an invalid config or a broken HAL */
    sw_mesh_t m;
    fk_t f;
    memset(&f, 0, sizeof f);
    sw_mesh_cfg_t bad = c;
    bad.channel = 0;
    CHECK(!sw_mesh_init(&m, &bad, &FHAL, &f, NULL, NULL));
    CHECK(!sw_mesh_init(&m, NULL, &FHAL, &f, NULL, NULL));
    CHECK(!sw_mesh_init(NULL, &c, &FHAL, &f, NULL, NULL));
    CHECK(!sw_mesh_init(&m, &c, NULL, &f, NULL, NULL));
    sw_mesh_hal_t h1 = FHAL, h2 = FHAL, h3 = FHAL;
    h1.radio_send = NULL;
    h2.now_ms = NULL;
    h3.own_mac = NULL;
    CHECK(!sw_mesh_init(&m, &c, &h1, &f, NULL, NULL));
    CHECK(!sw_mesh_init(&m, &c, &h2, &f, NULL, NULL));
    CHECK(!sw_mesh_init(&m, &c, &h3, &f, NULL, NULL));
}

static void test_tx(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_mesh_t m;
    fk_t f;
    sw_air_frame_t d;

    /* the F1 default: an empty id still announces (the N1 draft wants silence: tx_requires_id, below) */
    CHECK(!c.tx_requires_id);
    fk_start(&f, &m, &c);
    run_ticks(&f, &m, 900, 10);
    CHECK_INT(f.nsent, 2);
    CHECK_INT(sw_air_decode(f.last, f.last_len, SW, &d), SW_AIR_OK);
    CHECK_STR(d.id, "");
    CHECK_INT(sw_mesh_counters(&m)->tx_blocked_no_id, 0);

    /* with tx_requires_id nothing is sent while our id is empty; invalid ids are refused */
    c.tx_requires_id = true;
    fk_start(&f, &m, &c);
    run_ticks(&f, &m, 2000, 10);
    CHECK_INT(f.nsent, 0);
    CHECK(sw_mesh_counters(&m)->tx_blocked_no_id > 0);
    CHECK(!sw_mesh_set_id(&m, "drone"));
    CHECK(!sw_mesh_set_id(&m, "ABCDEFGHIJKLMNOPQ"));
    CHECK(!sw_mesh_set_id(&m, NULL));
    CHECK_STR(sw_mesh_get_id(&m), "");
    CHECK(sw_mesh_set_id(&m, "DRONE_1"));
    CHECK_STR(sw_mesh_get_id(&m), "DRONE_1");
    CHECK_INT(sw_mesh_broadcast(&m, (const uint8_t *)"x", 1, NULL), SW_MESH_OK);
    CHECK(!sw_mesh_set_id(&m, "bad"));
    CHECK_STR(sw_mesh_get_id(&m), "DRONE_1");

    /* tx_requires_id off: announces carry an empty id */
    sw_mesh_cfg_t c2 = c;
    c2.tx_requires_id = false;
    fk_start(&f, &m, &c2);
    fk_tick(&f, &m);
    CHECK_INT(f.nsent, 1);
    CHECK_INT(sw_air_decode(f.last, f.last_len, SW, &d), SW_AIR_OK);
    CHECK_STR(d.id, "");
    CHECK_INT(sw_mesh_send(&m, PEER_A, (const uint8_t *)"x", 1, NULL), SW_MESH_E_NO_PEER);

    /* announce cadence: the first tick announces, then every announce_ms; seq counts up by one per frame */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");
    c.state_hz = 1;
    sw_mesh_set_config(&m, &c);
    uint16_t want_seq = 0;
    int announces = 0;
    for (uint32_t t = 0; t <= 5000; t += 10) {
        int before = f.nsent;
        fk_tick(&f, &m);
        if (f.nsent > before) {
            announces++;
            CHECK_INT(f.last_len, 7 + 7 + 7);
            CHECK(f.last_bcast);
            CHECK_INT(sw_air_decode(f.last, f.last_len, SW, &d), SW_AIR_OK);
            CHECK_INT(d.type, SW_AIR_ANNOUNCE);
            CHECK_INT(d.seq, want_seq);
            CHECK_STR(d.id, "DRONE_1");
            CHECK_INT(d.caps, 0);                       /* ranging capability stays 0 */
            want_seq++;
            CHECK_INT(t % 500, 0);
        }
        f.now += 10;
    }
    CHECK_INT(announces, 11);
    CHECK_INT(sw_mesh_counters(&m)->tx_announce, 11);
    sw_mesh_set_id(&m, "DRONE_2");                       /* the NEXT announce carries the new id */
    int before = f.nsent;
    run_ticks(&f, &m, 500, 10);
    CHECK_INT(f.nsent - before, 1);
    sw_air_decode(f.last, f.last_len, SW, &d);
    CHECK_STR(d.id, "DRONE_2");

    /* the same ms twice, and a tick 5 s late: no double frame, no catch-up burst */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");
    fk_tick(&f, &m);
    fk_tick(&f, &m);
    fk_tick(&f, &m);
    CHECK_INT(f.nsent, 1);
    f.now += 5000;
    fk_tick(&f, &m);
    CHECK_INT(f.nsent, 2);
    fk_tick(&f, &m);
    CHECK_INT(f.nsent, 2);
    f.now += 499;
    fk_tick(&f, &m);
    CHECK_INT(f.nsent, 2);                               /* re-anchored: the next one is a full period after the late one */
    f.now += 1;
    fk_tick(&f, &m);
    CHECK_INT(f.nsent, 3);

    /* a radio that refuses frames is counted, and the seq does not advance */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");
    f.send_ok = false;
    fk_tick(&f, &m);
    CHECK_INT(sw_mesh_counters(&m)->tx_radio_fail, 1);
    CHECK_INT(sw_mesh_counters(&m)->tx_announce, 0);
    CHECK_INT(sw_mesh_broadcast(&m, (const uint8_t *)"x", 1, NULL), SW_MESH_E_RADIO);
    f.send_ok = true;
    f.now += 500;
    fk_tick(&f, &m);
    sw_air_decode(f.last, f.last_len, SW, &d);
    CHECK_INT(d.seq, 0);
}

static void test_state(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    c.announce_ms = 5000;        /* keep announces out of the way (the first tick sends one) */
    c.peer_timeout_ms = 10000;
    sw_mesh_t m;
    fk_t f;
    sw_air_frame_t d;
    uint8_t blob[SW_AIR_STATE_MAX + 1];
    memset(blob, 0xA5, sizeof blob);

    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");
    fk_tick(&f, &m);                                   /* the announce */
    CHECK_INT(f.nsent, 1);
    CHECK(!sw_mesh_state_fresh(&m));
    run_ticks(&f, &m, 1000, 10);
    CHECK_INT(f.nsent, 1);                              /* no state set: nothing advertised */
    CHECK_INT(sw_mesh_counters(&m)->state_stale_skips, 0);

    CHECK_INT(sw_mesh_set_state(&m, blob, SW_AIR_STATE_MAX + 1), SW_MESH_E_TOO_BIG);
    CHECK_INT(sw_mesh_set_state(&m, NULL, 5), SW_MESH_E_ARG);
    CHECK_INT(sw_mesh_set_state(&m, blob, SW_AIR_STATE_MAX), SW_MESH_OK);       /* the biggest blob fits one frame */
    CHECK(sw_mesh_state_fresh(&m));
    f.now += 30;
    sw_mesh_set_state(&m, blob, 20);
    int before = f.nsent;
    f.now += 70;                                        /* the slot is due: the state is 70 ms old */
    fk_tick(&f, &m);
    CHECK_INT(f.nsent - before, 1);
    CHECK_INT(sw_air_decode(f.last, f.last_len, SW, &d), SW_AIR_OK);
    CHECK_INT(d.type, SW_AIR_STATE);
    CHECK_INT(d.len, 20);
    CHECK_INT(d.age_ms, 70);
    CHECK_INT(d.seq, 1);                                /* shares the stream counter with the announce */

    /* 10 Hz for 10 s while the Pi keeps the state fresh; seqs are consecutive */
    int n = 0;
    uint16_t prev = d.seq;
    int gaps = 0;
    for (int i = 0; i < 1000; i++) {
        f.now += 10;
        if (i % 5 == 0) {
            sw_mesh_set_state(&m, blob, 20);
        }
        int b = f.nsent;
        fk_tick(&f, &m);
        if (f.nsent > b) {
            n += f.nsent - b;
            sw_air_decode(f.last, f.last_len, SW, &d);
            if (d.seq != (uint16_t)(prev + (f.nsent - b))) {      /* an announce may share the tick: the last frame is the state */
                gaps++;
            }
            prev = d.seq;
        }
    }
    CHECK(n >= 99 && n <= 103);                         /* 100 states + the announces at 0, 5 s and 10 s */
    CHECK_INT(gaps, 0);
    CHECK_INT(sw_mesh_counters(&m)->state_stale_skips, 0);

    /* the Pi stops: after state_max_age_ms nothing more goes out, and a counter counts the skipped slots */
    run_ticks(&f, &m, 600, 10);                         /* age passes 500 */
    uint32_t sent_then = sw_mesh_counters(&m)->tx_state;
    uint32_t skips = sw_mesh_counters(&m)->state_stale_skips;
    CHECK(!sw_mesh_state_fresh(&m));
    run_ticks(&f, &m, 3000, 10);
    CHECK_INT(sw_mesh_counters(&m)->tx_state, sent_then);   /* (announces still go out) */
    CHECK(sw_mesh_counters(&m)->state_stale_skips >= skips + 25);
    sw_mesh_set_state(&m, blob, 4);                     /* a fresh state resumes it */
    run_ticks(&f, &m, 100, 10);
    CHECK(sw_mesh_counters(&m)->tx_state > sent_then);

    /* clearing the state stops it without counting skips */
    sw_mesh_set_state(&m, NULL, 0);
    sent_then = sw_mesh_counters(&m)->tx_state;
    skips = sw_mesh_counters(&m)->state_stale_skips;
    run_ticks(&f, &m, 1000, 10);
    CHECK_INT(sw_mesh_counters(&m)->tx_state, sent_then);
    CHECK_INT(sw_mesh_counters(&m)->state_stale_skips, skips);

    /* the longest allowed max age (60 s): the age field still fits u16 */
    c.state_max_age_ms = 5000;
    sw_mesh_set_config(&m, &c);
    sw_mesh_set_state(&m, blob, 2);
    run_ticks(&f, &m, 4900, 100);
    sw_air_decode(f.last, f.last_len, SW, &d);
    CHECK(d.type == SW_AIR_STATE && d.age_ms >= 4000 && d.age_ms <= 5000);

    /* 3 Hz = a 333 ms period; the id gate */
    c.state_max_age_ms = 500;
    c.state_hz = 3;
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");
    fk_tick(&f, &m);
    for (int i = 0; i < 300; i++) {
        sw_mesh_set_state(&m, blob, 3);
        run_ticks(&f, &m, 10, 10);
    }
    CHECK(sw_mesh_counters(&m)->tx_state >= 8 && sw_mesh_counters(&m)->tx_state <= 10);   /* 3 Hz x 3 s */
    c.tx_requires_id = true;
    fk_start(&f, &m, &c);                               /* no id: the state is refused (and counted), nothing goes out */
    CHECK_INT(sw_mesh_set_state(&m, blob, 3), SW_MESH_E_NO_ID);
    CHECK(!sw_mesh_state_fresh(&m));
    run_ticks(&f, &m, 500, 10);
    CHECK_INT(f.nsent, 0);
    CHECK(sw_mesh_counters(&m)->tx_blocked_no_id > 0);
}

/* Contract 8.3 with the contract defaults: a drone with id "" says nothing; send, broadcast and set_state fail
 * with SW_MESH_E_NO_ID; as soon as the id is set the mesh talks at the contract pace (announce 1 s, state 5 Hz). */
static void test_empty_id_silence(void)
{
    sw_mesh_cfg_t c;
    sw_mesh_cfg_default(&c);
    CHECK(c.tx_requires_id);
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX];
    const uint8_t blob[4] = {1, 2, 3, 4};
    fk_start(&f, &m, &c);
    CHECK_STR(sw_mesh_get_id(&m), "");
    run_ticks(&f, &m, 5000, 10);
    CHECK_INT(f.nsent, 0);                                          /* no announce */
    CHECK_INT(sw_mesh_counters(&m)->tx_announce, 0);
    CHECK(sw_mesh_counters(&m)->tx_blocked_no_id >= 4);             /* it wanted to, once a second */

    size_t n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -55, buf, n);                   /* we hear peers while silent */
    CHECK_INT(f.joins, 1);
    CHECK_INT(sw_mesh_send(&m, PEER_A, blob, 4, NULL), SW_MESH_E_NO_ID);
    CHECK_INT(sw_mesh_broadcast(&m, blob, 4, NULL), SW_MESH_E_NO_ID);
    CHECK_INT(sw_mesh_set_state(&m, blob, 4), SW_MESH_E_NO_ID);
    CHECK_INT(sw_mesh_set_state(&m, NULL, 0), SW_MESH_E_NO_ID);
    run_ticks(&f, &m, 2000, 10);
    CHECK_INT(f.nsent, 0);

    CHECK(sw_mesh_set_id(&m, "DRONE_1"));                           /* the id arrives: now it talks */
    CHECK_INT(sw_mesh_set_state(&m, blob, 4), SW_MESH_OK);
    for (int i = 0; i < 200; i++) {                                 /* 2 s, the Pi repeating set_state every 100 ms */
        if (i % 10 == 0) {
            sw_mesh_set_state(&m, blob, 4);
        }
        run_ticks(&f, &m, 10, 10);
    }
    CHECK(sw_mesh_counters(&m)->tx_announce >= 2 && sw_mesh_counters(&m)->tx_announce <= 3);
    CHECK(sw_mesh_counters(&m)->tx_state >= 9 && sw_mesh_counters(&m)->tx_state <= 11);   /* 5 Hz x 2 s */
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 1, "DRONE_2", 0, NULL, 0);     /* it was silent for > 3 s: it is back */
    sw_mesh_on_radio_rx(&m, PEER_A, -55, buf, n);
    CHECK_INT(sw_mesh_send(&m, PEER_A, blob, 4, NULL), SW_MESH_OK);
    CHECK_INT(sw_mesh_broadcast(&m, blob, 4, NULL), SW_MESH_OK);
    CHECK(sw_mesh_set_id(&m, ""));                                  /* the id is cleared again: silence again */
    int sent = f.nsent;
    CHECK_INT(sw_mesh_broadcast(&m, blob, 4, NULL), SW_MESH_E_NO_ID);
    run_ticks(&f, &m, 3000, 10);
    CHECK_INT(f.nsent, sent);
}

/* Contract 8.2: peer_state is delivered at most state_hz times per peer (OUR state_hz), the newest wins, a held state is
 * delivered when the gate opens, at a tick. */
static size_t mk_state(uint8_t *buf, uint16_t seq, uint8_t tag, uint16_t age)
{
    sw_air_frame_t sf;
    memset(&sf, 0, sizeof sf);
    strcpy(sf.id, "DRONE_2");
    sf.type = SW_AIR_STATE;
    sf.seq = seq;
    sf.age_ms = age;
    sf.data = &tag;
    sf.len = 1;
    int r = sw_air_encode(buf, SW_AIR_FRAME_MAX, SW, &sf);
    return r > 0 ? (size_t)r : 0;
}

static void test_state_gate(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    c.state_hz = 5;                                      /* a 200 ms gate */
    c.announce_ms = 5000;
    c.peer_timeout_ms = 10000;
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX];
    fk_start(&f, &m, &c);
    CHECK(sw_mesh_set_id(&m, "DRONE_1"));
    const sw_mesh_counters_t *k = sw_mesh_counters(&m);
    uint16_t seq = 0;
    size_t n;

    n = mk_state(buf, seq++, 1, 7);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);        /* the gate is open: delivered at once */
    CHECK_INT(f.states, 1);
    CHECK_INT(f.last_b0, 1);
    CHECK_INT(f.last_age, 7);

    f.now += 50;
    n = mk_state(buf, seq++, 2, 7);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);        /* inside the gate: held */
    f.now += 50;
    n = mk_state(buf, seq++, 3, 7);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);        /* a newer one replaces it: 2 is dropped */
    CHECK_INT(f.states, 1);
    CHECK_INT(k->rx_state_held, 2);
    CHECK_INT(k->rx_state_replaced, 1);
    f.now += 50;
    fk_tick(&f, &m);                                    /* 150 ms after the first: still closed */
    CHECK_INT(f.states, 1);
    f.now += 49;
    fk_tick(&f, &m);                                    /* 199 ms */
    CHECK_INT(f.states, 1);
    f.now += 1;
    fk_tick(&f, &m);                                    /* 200 ms: the gate opens, the newest (3) goes out */
    CHECK_INT(f.states, 2);
    CHECK_INT(f.last_b0, 3);
    CHECK_INT(f.last_age, 7 + 100);                      /* it was held for 100 ms: age_ms is its age NOW */
    fk_tick(&f, &m);
    f.now += 100;
    fk_tick(&f, &m);
    CHECK_INT(f.states, 2);                              /* delivered once, not again */

    /* a state that arrives while the gate is open and nothing is held goes straight through; a held one is superseded */
    f.now += 200;                                        /* 300 ms after the delivery: open */
    n = mk_state(buf, seq++, 4, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.states, 3);
    CHECK_INT(f.last_b0, 4);
    f.now += 10;
    n = mk_state(buf, seq++, 5, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);        /* held */
    f.now += 190;                                        /* the gate is open, but no tick ran yet ... */
    n = mk_state(buf, seq++, 6, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);        /* ... a newer one arrives: it goes out, 5 is dropped for good */
    CHECK_INT(f.states, 4);
    CHECK_INT(f.last_b0, 6);
    f.now += 300;
    fk_tick(&f, &m);
    CHECK_INT(f.states, 4);

    /* a peer that is lost loses its held state: nothing is delivered for it afterwards */
    f.now += 100;
    n = mk_state(buf, seq++, 7, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);        /* gate: 400 ms since the last one: delivered */
    CHECK_INT(f.states, 5);
    f.now += 10;
    n = mk_state(buf, seq++, 8, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);        /* held */
    f.now += 20000;                                      /* a very late tick: the peer expires first, so its held state is not delivered */
    fk_tick(&f, &m);
    CHECK_INT(f.leaves, 1);
    CHECK_INT(f.states, 5);
    run_ticks(&f, &m, 1000, 10);
    CHECK_INT(f.states, 5);

    /* heard again: fresh start, the first state goes straight through */
    n = mk_state(buf, seq++, 9, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.states, 6);
    CHECK_INT(f.last_b0, 9);

    /* the gate follows our own state_hz at once: 10 Hz = 100 ms */
    c.state_hz = 10;
    CHECK(sw_mesh_set_config(&m, &c));
    f.now += 100;
    n = mk_state(buf, seq++, 10, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.states, 7);

    /* a held state's age saturates instead of wrapping */
    c.state_hz = 1;                                      /* a 1 s gate */
    CHECK(sw_mesh_set_config(&m, &c));
    f.now += 1000;
    n = mk_state(buf, seq++, 11, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.states, 8);
    f.now += 10;
    n = mk_state(buf, seq++, 12, 65530);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);        /* held, already 65.5 s old */
    run_ticks(&f, &m, 1000, 10);
    CHECK_INT(f.states, 9);
    CHECK_INT(f.last_age, 65535);

    /* three peers are gated independently */
    fk_start(&f, &m, &c);
    CHECK(sw_mesh_set_id(&m, "DRONE_1"));
    c.state_hz = 5;
    CHECK(sw_mesh_set_config(&m, &c));
    n = mk_state(buf, 0, 1, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    sw_air_frame_t sf;
    memset(&sf, 0, sizeof sf);
    strcpy(sf.id, "DRONE_3");
    sf.type = SW_AIR_STATE;
    uint8_t tag = 2;
    sf.data = &tag;
    sf.len = 1;
    int r = sw_air_encode(buf, sizeof buf, SW, &sf);
    f.now += 10;
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, (size_t)r);
    CHECK_INT(f.states, 2);                              /* B's gate is its own: not blocked by A's delivery */
}

/* the biggest frames with the longest id: air version 2 puts the sender id in every header */
static void test_size_limits(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_mesh_t m;
    fk_t f;
    sw_air_frame_t d;
    uint8_t pl[SW_AIR_PAYLOAD_MAX + 1];
    memset(pl, 0x42, sizeof pl);
    fk_start(&f, &m, &c);
    CHECK(sw_mesh_set_id(&m, "ABCDEFGHIJKLMNOP"));

    /* STATE carrying the contract's biggest `data` (180 bytes) = 24 + 2 + 180 = 206 bytes on air, 44 bytes of room left */
    CHECK_INT(sw_mesh_set_state(&m, pl, SW_AIR_DATA_MAX), SW_MESH_OK);
    fk_tick(&f, &m);
    fk_tick(&f, &m);
    CHECK_INT(sw_air_decode(f.last, f.last_len, SW, &d), SW_AIR_OK);
    CHECK_INT(d.type, SW_AIR_STATE);
    CHECK_INT(d.len, 180);
    CHECK_INT(f.last_len, 206);
    CHECK_STR(d.id, "ABCDEFGHIJKLMNOP");

    /* the biggest state and message the engine accepts fill exactly the 250 bytes ESP-NOW allows */
    CHECK_INT(sw_mesh_set_state(&m, pl, SW_AIR_STATE_MAX), SW_MESH_OK);
    f.now += 200;
    fk_tick(&f, &m);
    CHECK_INT(f.last_len, SW_AIR_FRAME_MAX);
    CHECK_INT(sw_mesh_set_state(&m, pl, SW_AIR_STATE_MAX + 1), SW_MESH_E_TOO_BIG);
    CHECK_INT(sw_mesh_broadcast(&m, pl, SW_AIR_PAYLOAD_MAX, NULL), SW_MESH_OK);
    CHECK_INT(f.last_len, SW_AIR_FRAME_MAX);
    CHECK_INT(sw_mesh_broadcast(&m, pl, SW_AIR_PAYLOAD_MAX + 1, NULL), SW_MESH_E_TOO_BIG);
}

static void test_send_api(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_mesh_t m;
    fk_t f;
    sw_air_frame_t d;
    uint8_t pl[SW_AIR_PAYLOAD_MAX + 1], buf[SW_AIR_FRAME_MAX];
    memset(pl, 0x42, sizeof pl);
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");

    /* unknown peer, oversize, bad args */
    uint16_t seq = 99;
    CHECK_INT(sw_mesh_send(&m, PEER_A, pl, 4, &seq), SW_MESH_E_NO_PEER);
    CHECK_INT(seq, 99);
    CHECK_INT(sw_mesh_send(&m, NULL, pl, 4, NULL), SW_MESH_E_ARG);
    CHECK_INT(sw_mesh_send(&m, PEER_A, NULL, 4, NULL), SW_MESH_E_ARG);
    CHECK_INT(sw_mesh_send(&m, PEER_A, pl, SW_AIR_PAYLOAD_MAX + 1, NULL), SW_MESH_E_TOO_BIG);
    CHECK_INT(sw_mesh_broadcast(&m, pl, SW_AIR_PAYLOAD_MAX + 1, NULL), SW_MESH_E_TOO_BIG);
    CHECK_INT(sw_mesh_broadcast(&m, NULL, 4, NULL), SW_MESH_E_ARG);
    CHECK_INT(f.nsent, 0);

    /* the peer joins (any valid frame), then unicast works; the largest payload fits */
    size_t n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -55, buf, n);
    CHECK_INT(f.joins, 1);
    CHECK_INT(sw_mesh_send(&m, PEER_A, pl, SW_AIR_PAYLOAD_MAX, &seq), SW_MESH_OK);
    CHECK_INT(f.last_len, SW_AIR_HDR_MIN + 7 + SW_AIR_PAYLOAD_MAX);          /* our id DRONE_1 is 7 characters */
    CHECK(!f.last_bcast);
    CHECK(sw_mac_equal(f.last_dst, PEER_A));
    CHECK_INT(sw_air_decode(f.last, f.last_len, SW, &d), SW_AIR_OK);
    CHECK_INT(d.type, SW_AIR_MSG);
    CHECK(d.flags & SW_AIR_F_UNICAST);
    CHECK_INT(d.seq, 0);
    CHECK_INT(seq, 0);
    sw_mesh_on_send_status(&m, PEER_A, true);
    CHECK_INT(sw_mesh_send(&m, PEER_A, pl, 0, &seq), SW_MESH_OK);                /* an empty message is fine */
    CHECK_INT(seq, 1);
    /* broadcasts use the stream counter, unicasts their own */
    CHECK_INT(sw_mesh_broadcast(&m, pl, 5, &seq), SW_MESH_OK);
    CHECK(f.last_bcast);
    sw_air_decode(f.last, f.last_len, SW, &d);
    CHECK((d.flags & SW_AIR_F_UNICAST) == 0);
    CHECK_INT(d.seq, 0);
    static const uint8_t broadcast_mac[SW_MAC_LEN] = {255,255,255,255,255,255};
    sw_mesh_on_send_status(&m, broadcast_mac, true);
    CHECK_INT(sw_mesh_broadcast(&m, pl, 5, &seq), SW_MESH_OK);
    CHECK_INT(seq, 1);
    CHECK_INT(sw_mesh_counters(&m)->tx_msg_uni, 2);
    CHECK_INT(sw_mesh_counters(&m)->tx_msg_bcast, 2);

    /* the peer leaves: send fails cleanly again; a unicast failure from the radio is reported */
    f.now += 2001;
    fk_tick(&f, &m);
    CHECK_INT(f.leaves, 1);
    CHECK_INT(sw_mesh_send(&m, PEER_A, pl, 4, NULL), SW_MESH_E_NO_PEER);
    sw_mesh_on_radio_rx(&m, PEER_A, -55, buf, n);                                 /* re-join */
    CHECK_INT(f.joins, 2);
    f.send_ok = false;
    CHECK_INT(sw_mesh_send(&m, PEER_A, pl, 4, &seq), SW_MESH_E_RADIO);
    f.send_ok = true;
    uint16_t s2;
    CHECK_INT(sw_mesh_send(&m, PEER_A, pl, 4, &s2), SW_MESH_OK);
    CHECK_INT(s2, 2);                                                             /* the failed one did not use a number */

    /* no id with tx_requires_id: refused */
    c.tx_requires_id = true;
    fk_start(&f, &m, &c);
    sw_mesh_on_radio_rx(&m, PEER_A, -55, buf, n);
    CHECK_INT(sw_mesh_send(&m, PEER_A, pl, 4, NULL), SW_MESH_E_NO_ID);
    CHECK_INT(sw_mesh_broadcast(&m, pl, 4, NULL), SW_MESH_E_NO_ID);

    /* send status feeds the per-peer counters; broadcast and unknown MACs are counted separately */
    sw_mesh_on_send_status(&m, PEER_A, true);
    sw_mesh_on_send_status(&m, PEER_A, true);
    sw_mesh_on_send_status(&m, PEER_A, false);
    sw_mesh_on_send_status(&m, PEER_B, true);
    static const uint8_t BC[SW_MAC_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    sw_mesh_on_send_status(&m, BC, true);
    sw_mesh_on_send_status(&m, BC, false);
    sw_mesh_on_send_status(&m, NULL, true);
    const sw_peer_t *p = sw_mesh_peer_find(&m, PEER_A);
    CHECK(p != NULL);
    CHECK_INT(p->tx_ok, 2);
    CHECK_INT(p->tx_fail, 1);
    const sw_mesh_counters_t *k = sw_mesh_counters(&m);
    CHECK_INT(k->tx_status_uni_ok, 2);
    CHECK_INT(k->tx_status_uni_fail, 1);
    CHECK_INT(k->tx_status_unknown, 1);
    CHECK_INT(k->tx_status_bcast_ok, 1);
    CHECK_INT(k->tx_status_bcast_fail, 1);
}

static void test_rx(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX + 10], pl[40];
    memset(pl, 7, sizeof pl);
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");
    const sw_mesh_counters_t *k = sw_mesh_counters(&m);

    /* error classes are counted separately and never reach the sink */
    size_t n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, f.mac, -50, buf, n);                      /* our own MAC */
    CHECK_INT(k->rx_own, 1);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, 3);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, NULL, 0);
    memset(buf + n, 0, sizeof buf - n);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, 251);
    CHECK_INT(k->rx_bad_len, 3);
    sw_mesh_on_radio_rx(&m, NULL, -50, buf, n);                        /* no source MAC: ignored */
    uint8_t b2[SW_AIR_FRAME_MAX];
    memcpy(b2, buf, n);
    b2[0] ^= 1;
    sw_mesh_on_radio_rx(&m, PEER_A, -50, b2, n);
    CHECK_INT(k->rx_bad_swarm, 1);
    memcpy(b2, buf, n);
    b2[2] = 9;
    sw_mesh_on_radio_rx(&m, PEER_A, -50, b2, n);
    CHECK_INT(k->rx_bad_version, 1);
    memcpy(b2, buf, n);
    b2[3] = 0x66;
    sw_mesh_on_radio_rx(&m, PEER_A, -50, b2, n);
    CHECK_INT(k->rx_bad_type, 1);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n - 1);
    CHECK_INT(k->rx_bad_payload, 1);
    CHECK_INT(sw_mesh_peer_active_count(&m), 0);
    CHECK_INT(f.joins, 0);
    CHECK_INT(k->rx_ok, 0);

    /* join with the announced id, then an id change, then a refresh with the same id */
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.joins, 1);
    CHECK_STR(f.last_id, "DRONE_2");
    CHECK_INT(f.ids, 0);
    CHECK_INT(sw_mesh_peer_active_count(&m), 1);
    CHECK_STR(sw_mesh_peer_at(&m, 0)->id, "DRONE_2");
    CHECK(sw_mesh_peer_find_id(&m, "DRONE_2") == sw_mesh_peer_find(&m, PEER_A));
    CHECK(sw_mesh_peer_find_id(&m, "DRONE_9") == NULL);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 1, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.ids, 0);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 2, "DRONE_7", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.ids, 1);
    CHECK_STR(f.last_id, "DRONE_7");
    CHECK_STR(f.last_old_id, "DRONE_2");
    CHECK_INT(k->peer_id_changes, 1);

    /* a peer first seen through a STATE frame has no id yet; its announce then reports "" -> id */
    n = mk(buf, SW_AIR_STATE, 0, 0, "", 0, pl, 10);
    sw_mesh_on_radio_rx(&m, PEER_B, -61, buf, n);
    CHECK_INT(f.joins, 2);
    CHECK_STR(f.last_id, "");
    CHECK_INT(f.states, 1);
    CHECK_INT(f.last_plen, 10);
    CHECK_INT(f.last_rssi, -61);
    CHECK(sw_mac_equal(f.last_src, PEER_B));
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 1, "DRONE_3", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -61, buf, n);
    CHECK_INT(f.ids, 2);
    CHECK_STR(f.last_old_id, "");

    /* STATE age is passed through; MSG unicast / broadcast; duplicates and late frames are not delivered twice */
    sw_air_frame_t sf;
    memset(&sf, 0, sizeof sf);
    strcpy(sf.id, "DRONE_3");
    sf.type = SW_AIR_STATE;
    sf.seq = 2;
    sf.age_ms = 123;
    sf.data = pl;
    sf.len = 5;
    int r = sw_air_encode(buf, sizeof buf, SW, &sf);
    f.now += 200;                                                       /* past the peer_state gate of the first state */
    sw_mesh_on_radio_rx(&m, PEER_B, -61, buf, (size_t)r);
    CHECK_INT(f.states, 2);
    CHECK_INT(f.last_age, 123);
    sw_mesh_on_radio_rx(&m, PEER_B, -61, buf, (size_t)r);              /* same seq again */
    CHECK_INT(f.states, 2);
    CHECK_INT(k->rx_seq_dup, 1);
    sf.seq = 4;                                                         /* seq 3 is skipped */
    r = sw_air_encode(buf, sizeof buf, SW, &sf);
    f.now += 200;
    sw_mesh_on_radio_rx(&m, PEER_B, -61, buf, (size_t)r);
    CHECK_INT(f.states, 3);
    CHECK_INT(sw_mesh_peer_find(&m, PEER_B)->lost, 1);
    sf.seq = 3;
    r = sw_air_encode(buf, sizeof buf, SW, &sf);
    sw_mesh_on_radio_rx(&m, PEER_B, -61, buf, (size_t)r);              /* a late (reordered) state must not overwrite a newer one */
    CHECK_INT(f.states, 3);
    CHECK_INT(k->rx_seq_old, 1);
    CHECK_INT(sw_mesh_peer_find(&m, PEER_B)->lost, 0);                  /* ... but the frame did arrive: not lost */
    sf.seq = 1;                                                         /* seq 1 (the announce) was seen before: duplicate */
    r = sw_air_encode(buf, sizeof buf, SW, &sf);
    sw_mesh_on_radio_rx(&m, PEER_B, -61, buf, (size_t)r);
    CHECK_INT(f.states, 3);
    CHECK_INT(k->rx_seq_dup, 2);
    n = mk(buf, SW_AIR_MSG, SW_AIR_F_UNICAST, 77, "DRONE_3", 0, pl, 33);
    sw_mesh_on_radio_rx(&m, PEER_B, -62, buf, n);
    CHECK_INT(f.msgs, 1);
    CHECK(f.last_uni);
    CHECK_INT(f.last_seq, 77);
    CHECK_INT(f.last_plen, 33);
    sw_mesh_on_radio_rx(&m, PEER_B, -62, buf, n);                      /* unicast is not stream-checked: delivered again */
    CHECK_INT(f.msgs, 2);
    n = mk(buf, SW_AIR_MSG, 0, 5, "DRONE_3", 0, pl, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -62, buf, n);
    CHECK_INT(f.msgs, 3);
    CHECK(!f.last_uni);
    CHECK_INT(f.last_plen, 0);
    const sw_peer_t *pb = sw_mesh_peer_find(&m, PEER_B);
    CHECK_INT(pb->lost, 0);                                             /* seq 0..5 all seen: no gaps */
    n = mk(buf, SW_AIR_MSG, 0, 7, "DRONE_3", 0, pl, 4);                      /* seq 6 skipped */
    sw_mesh_on_radio_rx(&m, PEER_B, -62, buf, n);
    CHECK_INT(f.msgs, 4);
    CHECK_INT(pb->lost, 1);
    n = mk(buf, SW_AIR_MSG, 0, 6, "DRONE_3", 0, pl, 5);                      /* it arrives late: still delivered, no longer lost */
    sw_mesh_on_radio_rx(&m, PEER_B, -62, buf, n);
    CHECK_INT(f.msgs, 5);
    CHECK_INT(f.last_plen, 5);
    CHECK_INT(pb->lost, 0);
    CHECK_INT(k->rx_seq_old, 2);

    /* reserved ranging frames: counted by sw_ranging, not delivered anywhere, but they keep the peer alive */
    uint8_t types[] = {SW_AIR_RANGE_POLL, SW_AIR_RANGE_RESP, SW_AIR_RANGE_FINAL, SW_AIR_RANGE_REPORT, SW_AIR_RANGE_SCHED};
    for (size_t i = 0; i < sizeof types; i++) {
        n = mk(buf, types[i], 0, 0, "DRONE_7", 0, pl, 9);
        sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    }
    const sw_ranging_t *rg = sw_mesh_ranging(&m);
    CHECK_INT(rg->rx_poll, 1);
    CHECK_INT(rg->rx_resp, 1);
    CHECK_INT(rg->rx_final, 1);
    CHECK_INT(rg->rx_report, 1);
    CHECK_INT(rg->rx_sched, 1);
    CHECK_INT(sw_ranging_rx_total(rg), 5);
    CHECK_INT(sw_ranging_caps(rg), 0);
    n = mk(buf, 0x1F, 0, 0, "DRONE_7", 0, pl, 9);                            /* inside the reserved block, no name yet */
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(rg->rx_other, 1);
    CHECK_INT(sw_ranging_rx_total(rg), 6);
    CHECK_INT(f.msgs, 5);
    CHECK_INT(sw_mesh_peer_find(&m, PEER_A)->last_seen_ms, f.now);
    sw_ranging_on_frame((sw_ranging_t *)rg, 0x7F, PEER_A, NULL, 0);    /* a type outside the block is counted as other */
    CHECK_INT(sw_ranging_rx_total(rg), 7);

    /* duplicate id: another MAC announcing a known id, and a MAC announcing OUR id */
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 8, "DRONE_7", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);                       /* PEER_A already is DRONE_7 */
    CHECK_INT(f.dups, 1);
    CHECK_INT(k->rx_dup_id, 1);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 9, "DRONE_1", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);                       /* ours */
    CHECK_INT(f.dups, 2);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 10, "", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);                       /* an empty id is never a duplicate */
    CHECK_INT(f.dups, 2);

    /* counters clear */
    sw_mesh_counters_clear(&m);
    CHECK_INT(k->rx_ok, 0);
    CHECK_INT(sw_mesh_peer_active_count(&m), 2);

    /* a NULL sink and NULL callbacks are fine */
    fk_t g;
    sw_mesh_t m2;
    memset(&g, 0, sizeof g);
    g.send_ok = true;
    memcpy(g.mac, f.mac, SW_MAC_LEN);
    CHECK(sw_mesh_init(&m2, &c, &FHAL, &g, NULL, NULL));
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m2, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_STATE, 0, 1, "DRONE_2", 0, pl, 3);
    sw_mesh_on_radio_rx(&m2, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_MSG, 0, 2, "DRONE_2", 0, pl, 3);
    sw_mesh_on_radio_rx(&m2, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 3, "DRONE_8", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m2, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 4, "DRONE_8", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m2, PEER_B, -50, buf, n);
    g.now += 5000;
    sw_mesh_tick(&m2);
    CHECK_INT(sw_mesh_peer_active_count(&m2), 0);
    sw_mesh_sink_t empty;
    memset(&empty, 0, sizeof empty);
    CHECK(sw_mesh_init(&m2, &c, &FHAL, &g, &empty, NULL));
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m2, PEER_A, -50, buf, n);
    g.now += 5000;
    sw_mesh_tick(&m2);
    CHECK_INT(sw_mesh_counters(&m2)->peer_leaves, 1);

    /* a full table: a 17th MAC is ignored and counted, nobody is evicted */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");
    for (int i = 0; i < SW_PEERS_MAX; i++) {
        uint8_t mac[SW_MAC_LEN] = {0x02, 0, 0, 0, 1, (uint8_t)i};
        n = mk(buf, SW_AIR_MSG, 0, 0, NULL, 0, pl, 1);
        sw_mesh_on_radio_rx(&m, mac, -50, buf, n);
    }
    CHECK_INT(sw_mesh_peer_active_count(&m), SW_PEERS_MAX);
    CHECK_INT(f.msgs, SW_PEERS_MAX);
    uint8_t extra[SW_MAC_LEN] = {0x02, 0, 0, 0, 2, 0};
    sw_mesh_on_radio_rx(&m, extra, -50, buf, n);
    CHECK_INT(sw_mesh_counters(&m)->rx_peers_full, 1);
    CHECK_INT(f.msgs, SW_PEERS_MAX);                                    /* its message was not delivered */
    CHECK_INT(sw_mesh_peer_active_count(&m), SW_PEERS_MAX);
}

static void test_time(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX];

    /* a lone node becomes the origin after timebase_hold_ms, not before */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "DRONE_1");
    CHECK(!sw_mesh_time_synced(&m));
    run_ticks(&f, &m, 990, 10);
    CHECK(!sw_mesh_time_synced(&m));
    run_ticks(&f, &m, 20, 10);
    CHECK(sw_mesh_time_synced(&m));
    CHECK(sw_mac_equal(sw_mesh_time_reference(&m), f.mac));
    CHECK_INT(sw_mesh_time_now(&m), f.now);

    /* a node WITHOUT the time (just booted) adopts the first valid announce, even from a higher MAC */
    fk_start(&f, &m, &c);
    uint8_t hi[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x90};
    size_t n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_9", 777777, NULL, 0);                      /* not valid: ignored */
    sw_mesh_on_radio_rx(&m, hi, -50, buf, n);
    CHECK(!sw_mesh_time_synced(&m));
    n = mk(buf, SW_AIR_ANNOUNCE, SW_AIR_F_TIME_VALID, 1, "DRONE_9", 777777, NULL, 0);
    sw_mesh_on_radio_rx(&m, hi, -50, buf, n);
    CHECK(sw_mesh_time_synced(&m));
    CHECK_INT(sw_mesh_time_now(&m), 777777);
    f.now += 250;
    CHECK_INT(sw_mesh_time_now(&m), 777777 + 250);
    /* we have the lowest MAC (0x50 < 0x90), so we are the reference now: the higher node's announces are ignored */
    CHECK(sw_mac_equal(sw_mesh_time_reference(&m), f.mac));
    n = mk(buf, SW_AIR_ANNOUNCE, SW_AIR_F_TIME_VALID, 2, "DRONE_9", 5, NULL, 0);
    sw_mesh_on_radio_rx(&m, hi, -50, buf, n);
    CHECK_INT(sw_mesh_time_now(&m), 777777 + 250);
    /* our announce says "valid" and carries our mesh time */
    sw_air_frame_t d;
    sw_mesh_set_id(&m, "DRONE_1");
    fk_tick(&f, &m);
    CHECK_INT(sw_air_decode(f.last, f.last_len, SW, &d), SW_AIR_OK);
    CHECK(d.flags & SW_AIR_F_TIME_VALID);
    CHECK_INT(d.mesh_time_ms, 777777 + 250);
}

/* Contract 8.3, as aligned in F1b: a frame from another MAC with the id of an ACTIVE peer (or our own id) is ignored and
 * reported once per (MAC, id) */
static void test_dup_id_once(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX];
    size_t n;
    uint16_t seq = 0;
    fk_start(&f, &m, &c);
    CHECK(sw_mesh_set_id(&m, "DRONE_1"));

    /* A holds DRONE_7. B announces the same id 20 times: ignored, the counter counts all, the sink hears one */
    n = mk(buf, SW_AIR_ANNOUNCE, 0, seq++, "DRONE_7", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.dups, 0);
    CHECK_INT(f.joins, 1);
    for (int i = 0; i < 20; i++) {
        f.now += 100;
        n = mk(buf, SW_AIR_ANNOUNCE, 0, (uint16_t)(100 + i), "DRONE_7", 0, NULL, 0);
        sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
        n = mk(buf, SW_AIR_ANNOUNCE, 0, (uint16_t)(1 + i), "DRONE_7", 0, NULL, 0);
        sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);          /* the holder keeps announcing: it is NOT a duplicate */
    }
    CHECK_INT(f.dups, 1);                                        /* B once, not 20 */
    CHECK_STR(f.last_id, "DRONE_7");
    CHECK(sw_mac_equal(f.last_dup_src, PEER_B));
    CHECK_INT(sw_mesh_counters(&m)->rx_dup_id, 20);              /* the counter is not rate-limited */
    CHECK_INT(f.joins, 1);                                       /* B never joined ... */
    CHECK(sw_mesh_peer_find(&m, PEER_B) == NULL);                /* ... and has no entry */
    CHECK_INT(sw_mesh_peer_total(&m), 1);
    CHECK_INT(sw_mesh_counters(&m)->rx_ok, 21);                  /* only A's 20 + 1 frames were processed */
    CHECK_INT(f.msgs + f.states, 0);                             /* nothing from B reaches the sink: no delivery */
    n = mk(buf, SW_AIR_MSG, 0, 500, "DRONE_7", 0, (const uint8_t *)"zz", 2);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);                /* not only announces: any frame with the taken id */
    CHECK_INT(f.msgs, 0);
    CHECK_INT(f.dups, 1);
    CHECK_INT(sw_mesh_counters(&m)->rx_dup_id, 21);

    /* a frame with OUR id from another MAC is ignored too, once */
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 200, "DRONE_1", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    CHECK_INT(f.dups, 2);
    CHECK_STR(f.last_id, "DRONE_1");
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 201, "DRONE_1", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    CHECK_INT(f.dups, 2);
    CHECK(sw_mesh_peer_find(&m, PEER_B) == NULL);

    /* B changes to a unique id: it joins (it is no longer a duplicate); asking for the taken id again is reported again */
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 202, "DRONE_9", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    CHECK_INT(f.dups, 2);
    CHECK_INT(f.joins, 2);
    CHECK_STR(sw_mesh_peer_find(&m, PEER_B)->id, "DRONE_9");
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 203, "DRONE_1", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    CHECK_INT(f.dups, 3);
    CHECK_STR(sw_mesh_peer_find(&m, PEER_B)->id, "DRONE_9");     /* the ignored frame did not change its id */

    /* our own id changes: every verdict is new */
    CHECK(sw_mesh_set_id(&m, "DRONE_2"));
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 204, "DRONE_1", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);                /* no clash any more: B takes the id */
    CHECK_INT(f.dups, 3);
    CHECK_STR(sw_mesh_peer_find(&m, PEER_B)->id, "DRONE_1");
    CHECK(sw_mesh_set_id(&m, "DRONE_1"));                        /* now it clashes with ours */
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 205, "DRONE_1", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    CHECK_INT(f.dups, 4);
    CHECK(sw_mesh_set_id(&m, "DRONE_1"));                        /* setting the same id again changes nothing */
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 206, "DRONE_1", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    CHECK_INT(f.dups, 4);
}

/* A lost peer stays listed, comes back by itself, and its id is free for a new board (a board swap, not a duplicate).
 * A full table reuses the oldest lost entry and never an active one. Contract 8.1 `peers` and 8.2 `peer`. */
static void test_lost_peers(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX];
    size_t n;
    const uint8_t blob[2] = {1, 2};
    fk_start(&f, &m, &c);
    CHECK(sw_mesh_set_id(&m, "DRONE_1"));

    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_3", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -52, buf, n);
    CHECK_INT(sw_mesh_peer_active_count(&m), 2);
    CHECK_INT(sw_mesh_peer_total(&m), 2);
    CHECK_INT(sw_mesh_peer_at(&m, 0)->state, SW_PEER_ACTIVE);
    CHECK_INT(sw_mesh_peer_age_ms(&m, sw_mesh_peer_at(&m, 0)), 0);

    /* B keeps talking, A falls silent for more than the timeout (2 s): A is lost, listed, not counted as active */
    for (int i = 0; i < 6; i++) {
        run_ticks(&f, &m, 500, 100);
        n = mk(buf, SW_AIR_ANNOUNCE, 0, (uint16_t)(1 + i), "DRONE_3", 0, NULL, 0);
        sw_mesh_on_radio_rx(&m, PEER_B, -52, buf, n);
    }
    CHECK_INT(f.leaves, 1);
    CHECK_INT(sw_mesh_peer_total(&m), 2);
    CHECK_INT(sw_mesh_peer_active_count(&m), 1);
    const sw_peer_t *pa = sw_mesh_peer_find(&m, PEER_A);
    CHECK(pa != NULL && pa->state == SW_PEER_LOST);
    CHECK_STR(pa->id, "DRONE_2");
    CHECK(sw_mesh_peer_age_ms(&m, pa) >= 2000);
    CHECK(sw_mesh_peer_find_id(&m, "DRONE_2") == NULL);          /* by id: active peers only ... */
    CHECK(sw_mesh_peer_find_id(&m, "DRONE_3") != NULL);
    CHECK_INT(sw_mesh_send(&m, PEER_A, blob, 2, NULL), SW_MESH_E_NO_PEER);   /* ... and nothing is sent to a lost one */
    CHECK_INT(sw_mesh_send(&m, PEER_B, blob, 2, NULL), SW_MESH_OK);
    run_ticks(&f, &m, 5000, 100);                                /* a lost peer is not reported lost again */
    CHECK_INT(f.leaves, 2);                                      /* (B has fallen silent now: its own leave) */

    /* a frame from the lost MAC: active again, a join, with the same table slot (no second entry) */
    int joins = f.joins;
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 9, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -48, buf, n);
    CHECK_INT(f.joins, joins + 1);
    CHECK_INT(sw_mesh_peer_total(&m), 2);
    CHECK_INT(sw_mesh_peer_find(&m, PEER_A)->state, SW_PEER_ACTIVE);
    CHECK_INT(sw_mesh_peer_active_count(&m), 1);
    CHECK_INT(sw_mesh_send(&m, PEER_A, blob, 2, NULL), SW_MESH_OK);

    /* board swap: A is lost again; a NEW MAC (C) announces A's id: it replaces the lost entry, no dup_id */
    uint8_t PEER_C[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x13};
    run_ticks(&f, &m, 3000, 100);
    CHECK_INT(sw_mesh_peer_find(&m, PEER_A)->state, SW_PEER_LOST);
    int dups = f.dups;
    joins = f.joins;
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_C, -49, buf, n);
    CHECK_INT(f.dups, dups);                                     /* NOT a duplicate */
    CHECK_INT(f.joins, joins + 1);
    CHECK(sw_mesh_peer_find(&m, PEER_A) == NULL);                /* the old board's entry is gone */
    CHECK(sw_mesh_peer_find(&m, PEER_C) != NULL);
    CHECK(sw_mesh_peer_find_id(&m, "DRONE_2") == sw_mesh_peer_find(&m, PEER_C));
    CHECK_INT(sw_mesh_peer_total(&m), 2);                        /* B (lost) and C */
    /* the old board comes back while the new one is active: now IT is the duplicate */
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 20, "DRONE_2", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -49, buf, n);
    CHECK_INT(f.dups, dups + 1);
    CHECK(sw_mac_equal(f.last_dup_src, PEER_A));
    CHECK(sw_mesh_peer_find(&m, PEER_A) == NULL);

    /* the id of a lost peer taken by a MAC that is already a peer (an id change): the lost entry goes too */
    run_ticks(&f, &m, 3000, 100);                                /* everybody is lost now */
    CHECK_INT(sw_mesh_peer_active_count(&m), 0);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 30, "DRONE_3", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_C, -49, buf, n);                /* C revives (as itself) but now calls itself DRONE_3 */
    CHECK(sw_mesh_peer_find(&m, PEER_B) == NULL);            /* B was the lost DRONE_3 */
    CHECK_STR(sw_mesh_peer_find(&m, PEER_C)->id, "DRONE_3");
    CHECK_INT(sw_mesh_peer_total(&m), 1);

    /* a full table (16 peers): lost entries are reused oldest first, active ones never */
    fk_start(&f, &m, &c);
    CHECK(sw_mesh_set_id(&m, "DRONE_1"));
    for (int i = 0; i < SW_PEERS_MAX; i++) {
        uint8_t mac[SW_MAC_LEN] = {0x02, 0, 0, 0, 1, (uint8_t)i};
        char id[SW_ID_MAX + 1];
        snprintf(id, sizeof id, "P%d", i);
        n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, id, 0, NULL, 0);
        sw_mesh_on_radio_rx(&m, mac, -50, buf, n);
        f.now += 100;
    }
    CHECK_INT(sw_mesh_peer_active_count(&m), SW_PEERS_MAX);
    uint8_t extra[SW_MAC_LEN] = {0x02, 0, 0, 0, 2, 0};
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "EXTRA", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, extra, -50, buf, n);                 /* every slot is active: dropped, nobody evicted */
    CHECK_INT(sw_mesh_counters(&m)->rx_peers_full, 1);
    CHECK(sw_mesh_peer_find(&m, extra) == NULL);
    f.now += 2000 - 100 * SW_PEERS_MAX + 105;                    /* peers 0 and 1 are now older than the timeout */
    fk_tick(&f, &m);
    unsigned lost_n = SW_PEERS_MAX - sw_mesh_peer_active_count(&m);
    CHECK(lost_n >= 2 && lost_n < SW_PEERS_MAX);
    uint8_t first[SW_MAC_LEN] = {0x02, 0, 0, 0, 1, 0};
    uint8_t second[SW_MAC_LEN] = {0x02, 0, 0, 0, 1, 1};
    CHECK_INT(sw_mesh_peer_find(&m, first)->state, SW_PEER_LOST);
    sw_mesh_on_radio_rx(&m, extra, -50, buf, n);                 /* a new MAC takes the OLDEST lost entry (peer 0) */
    CHECK(sw_mesh_peer_find(&m, extra) != NULL);
    CHECK_INT(sw_mesh_peer_find(&m, extra)->state, SW_PEER_ACTIVE);
    CHECK(sw_mesh_peer_find(&m, first) == NULL);
    CHECK(sw_mesh_peer_find(&m, second) != NULL);                /* the next oldest is still there */
    CHECK_INT(sw_mesh_peer_total(&m), SW_PEERS_MAX);
    CHECK_INT(sw_mesh_counters(&m)->rx_peers_full, 1);
}

static void test_sent_results(void)
{
    sw_mesh_cfg_t c;
    sw_mesh_cfg_default(&c);
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX];
    const uint8_t data[] = "{}";
    static const uint8_t bc[SW_MAC_LEN] = {255,255,255,255,255,255};
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    size_t n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "A", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "B", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    sw_mesh_set_state(&m, data, 2);
    sw_mesh_tick(&m); /* ANNOUNCE occupies broadcast; STATE must retry, not lose this period */
    CHECK_INT(m.pend_n, 1);
    CHECK_INT(m.cnt.tx_state, 0);
    CHECK_INT(sw_mesh_broadcast(&m, data, 2, NULL), SW_MESH_E_QUEUE_FULL);
    sw_mesh_on_send_status(&m, bc, true);
    f.now += 10;
    sw_mesh_tick(&m);
    CHECK_INT(m.cnt.tx_state, 1);
    CHECK_INT(f.sent_results, 0);
    sw_mesh_on_send_status(&m, bc, false); /* no API result for an internal frame */
    uint16_t bseq, aseq, aseq2, b2seq;
    CHECK_INT(sw_mesh_broadcast(&m, data, 2, &bseq), SW_MESH_OK);
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, &aseq), SW_MESH_OK);
    int sent = f.nsent;
    uint16_t unchanged = 54321;
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, &unchanged), SW_MESH_E_QUEUE_FULL);
    CHECK_INT(unchanged, 54321);
    CHECK_INT(f.nsent, sent); /* no second frame can produce an ACK that would be assigned to the first */
    CHECK_INT(sw_mesh_next_seq(&m, true), (uint16_t)(aseq + 1));
    CHECK_INT(sw_mesh_send(&m, PEER_B, data, 2, &b2seq), SW_MESH_OK);
    sw_mesh_on_send_status(&m, PEER_B, true); /* destination queues are independent */
    CHECK_INT(f.sent_seq, b2seq);
    CHECK(f.sent_uni && f.sent_ok);
    sw_mesh_on_send_status(&m, PEER_A, false);
    CHECK_INT(f.sent_seq, aseq);
    CHECK(!f.sent_ok);
    CHECK_INT(f.sent_reason, SW_SENT_TX_FAIL);
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, &aseq2), SW_MESH_OK);
    sw_mesh_on_send_status(&m, PEER_A, true);
    CHECK_INT(f.sent_seq, aseq2);
    CHECK(f.sent_ok);
    sw_mesh_on_send_status(&m, bc, true);
    CHECK_INT(f.sent_seq, bseq);
    CHECK(!f.sent_uni && f.sent_ok);
    CHECK_INT(f.sent_results, 4);
    sw_mesh_on_send_status(&m, bc, true);
    CHECK_INT(f.sent_results, 4);
    CHECK_INT(m.cnt.tx_status_nomatch, 1);

    /* Missing callback at exactly SW_CFG_SENT_TIMEOUT_MS, wrapping local clock. Destination stays blocked until late callback arrives. */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "A", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    f.now = UINT32_MAX - 50;
    m.next_announce_ms = f.now + 1000;
    m.next_state_ms = f.now + 1000;
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, &aseq), SW_MESH_OK);
    f.now += 20;
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, NULL), SW_MESH_E_QUEUE_FULL);
    CHECK_INT(f.sent_results, 0);
    f.now += SW_CFG_SENT_TIMEOUT_MS - 20 - 1;
    sw_mesh_tick(&m);
    CHECK_INT(f.sent_results, 0);
    f.now++;
    sw_mesh_tick(&m);
    CHECK_INT(f.sent_results, 1);
    CHECK_INT(f.sent_seq, aseq);
    CHECK_INT(f.sent_reason, SW_SENT_TX_FAIL);
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, NULL), SW_MESH_E_QUEUE_FULL);
    CHECK_INT(sw_mesh_broadcast(&m, data, 2, &bseq), SW_MESH_OK);
    sw_mesh_on_send_status(&m, bc, true);
    CHECK_INT(f.sent_results, 2);
    CHECK(f.sent_ok);
    f.now += SW_CFG_STATUS_LOST_MS / 2;
    sw_mesh_on_send_status(&m, PEER_A, true); /* late ACK (before SW_CFG_STATUS_LOST_MS) consumes marker, never reverses failure */
    CHECK_INT(f.sent_results, 2);
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, &aseq), SW_MESH_OK);
    f.now += SW_CFG_SENT_TIMEOUT_MS; /* callback itself enforces deadline, with no preceding tick */
    sw_mesh_on_send_status(&m, PEER_A, true);
    CHECK_INT(f.sent_results, 3);
    CHECK(!f.sent_ok);
    CHECK_INT(m.pend_n, 0);
    CHECK_INT(m.cnt.tx_status_timeout, 2);

    /* The static table of awaited statuses can fill up (24 destinations, none heard from): nothing more is sent, nothing is
     * sent untracked. The markers are built directly: with the reclaim after SW_CFG_STATUS_LOST_MS they cannot pile up over
     * minutes any more, only within one such window. */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    for (unsigned j = 0; j < SW_CFG_PENDING_MAX; j++) {
        sw_pend_t *e = &m.pend[m.pend_n++];
        memset(e, 0, sizeof *e);
        e->dst[0] = 2; e->dst[5] = (uint8_t)(j + 1);
        e->sent_ms = f.now;
    }
    CHECK_INT(m.pend_n, SW_CFG_PENDING_MAX);
    sent = f.nsent;
    CHECK_INT(sw_mesh_broadcast(&m, data, 2, &unchanged), SW_MESH_E_QUEUE_FULL);
    CHECK_INT(f.nsent, sent);
    CHECK_INT(m.cnt.tx_pend_full, 1);
    f.now += SW_CFG_STATUS_LOST_MS;                                /* none of them ever reports: all are reclaimed, the table is usable again */
    CHECK_INT(sw_mesh_broadcast(&m, data, 2, &unchanged), SW_MESH_OK);
    CHECK_INT(m.pend_n, 1);
    CHECK_INT(m.cnt.tx_status_lost, SW_CFG_PENDING_MAX);
    CHECK_INT(sw_mesh_time_offset_ms(&m), 0);
    m.tb.offset = -1234;
    CHECK_INT(sw_mesh_time_offset_ms(&m), -1234);
    CHECK_INT(sw_mesh_time_now(&m), f.now - 1234);
}

/* F2b 1b: a radio send status that never arrives must not silence its destination for good. After SW_CFG_STATUS_LOST_MS the
 * engine removes the marker (tx_status_lost). Nothing is sent to that destination while it is blocked, so a status that
 * turns up later still finds no frame to be attributed to (tx_status_nomatch). */
static void test_status_lost(void)
{
    sw_mesh_cfg_t c;
    sw_mesh_cfg_default(&c);
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX];
    const uint8_t data[] = "{}";
    static const uint8_t bc[SW_MAC_LEN] = {255, 255, 255, 255, 255, 255};
    CHECK(SW_CFG_STATUS_LOST_MS > SW_CFG_SENT_TIMEOUT_MS);          /* the deadline for `sent` comes first */
    CHECK(SW_CFG_STATUS_LOST_MS < c.peer_timeout_ms);               /* and the destination is back before the peers give us up */

    /* ---- broadcast: the status of the announce is lost, announces and state resume after SW_CFG_STATUS_LOST_MS ---- */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    sw_mesh_set_state(&m, data, 2);
    uint32_t t0 = f.now;
    sw_mesh_tick(&m);                                              /* the announce goes out; no status ever comes */
    CHECK_INT(m.cnt.tx_announce, 1);
    CHECK_INT(f.nsent, 1);
    while ((uint32_t)(f.now - t0) < SW_CFG_STATUS_LOST_MS - SW_CFG_TICK_MS) {
        f.now += SW_CFG_TICK_MS;
        if ((f.now - t0) % 100 == 0) sw_mesh_set_state(&m, data, 2);   /* the Pi keeps feeding the state */
        sw_mesh_tick(&m);
    }
    CHECK_INT(f.nsent, 1);                                         /* blocked: neither announces nor state, as before */
    CHECK_INT(m.cnt.tx_status_lost, 0);
    CHECK(m.cnt.tx_pend_full > 0);
    f.now += SW_CFG_TICK_MS - 1;                                   /* 1 ms short of the limit: still blocked */
    sw_mesh_tick(&m);
    CHECK_INT(f.nsent, 1);
    CHECK_INT(m.cnt.tx_status_lost, 0);
    f.now++;                                                       /* exactly SW_CFG_STATUS_LOST_MS after the frame */
    sw_mesh_set_state(&m, data, 2);
    sw_mesh_tick(&m);
    CHECK_INT(m.cnt.tx_status_lost, 1);
    CHECK_INT(m.cnt.tx_announce, 2);                               /* the announce is back at once */
    CHECK_INT(f.nsent, 2);
    CHECK_INT(m.pend_n, 1);
    sw_mesh_on_send_status(&m, bc, true);                          /* the new announce is acknowledged normally ... */
    CHECK_INT(m.pend_n, 0);
    CHECK_INT(m.cnt.tx_status_bcast_ok, 1);
    CHECK_INT(m.cnt.tx_status_nomatch, 0);
    f.now += SW_CFG_TICK_MS;
    sw_mesh_set_state(&m, data, 2);
    sw_mesh_tick(&m);
    CHECK_INT(m.cnt.tx_state, 1);                                  /* ... and the state resumes */
    sw_mesh_on_send_status(&m, bc, true);
    CHECK_INT(m.cnt.tx_status_lost, 1);                            /* healthy again: nothing more is reclaimed */

    /* a late status for the removed marker, before anything new was sent to that destination: counted, attributed to nothing */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    t0 = f.now;
    sw_mesh_tick(&m);                                              /* announce, no status */
    f.now += SW_CFG_STATUS_LOST_MS;
    sw_mesh_on_send_status(&m, bc, true);                          /* the marker is reclaimed on the way in, the status finds nobody */
    CHECK_INT(m.cnt.tx_status_lost, 1);
    CHECK_INT(m.cnt.tx_status_nomatch, 1);
    CHECK_INT(m.pend_n, 0);
    CHECK_INT(f.sent_results, 0);
    sw_mesh_tick(&m);                                              /* the engine resumes, and its frame is acknowledged by ITS status */
    CHECK_INT(m.cnt.tx_announce, 2);
    CHECK_INT(m.pend_n, 1);
    sw_mesh_on_send_status(&m, bc, false);
    CHECK_INT(m.pend_n, 0);
    CHECK_INT(m.cnt.tx_status_nomatch, 1);

    /* a status that arrives before the limit is an ordinary late status: the marker is consumed, nothing is counted as lost */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    sw_mesh_tick(&m);
    f.now += SW_CFG_STATUS_LOST_MS - 1;
    sw_mesh_on_send_status(&m, bc, true);
    CHECK_INT(m.cnt.tx_status_lost, 0);
    CHECK_INT(m.cnt.tx_status_nomatch, 0);
    CHECK_INT(m.pend_n, 0);

    /* ---- unicast: the API send gets `sent` ok:false at the deadline as before, the destination is usable after the limit ---- */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    size_t n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "A", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "B", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    m.next_announce_ms = f.now + 100000;                           /* no announces or state: only the unicast frames matter here */
    m.next_state_ms = f.now + 100000;
    t0 = f.now;
    uint16_t seq1, seq2;
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, &seq1), SW_MESH_OK);   /* its status never arrives */
    CHECK_INT(sw_mesh_send(&m, PEER_B, data, 2, NULL), SW_MESH_OK);
    sw_mesh_on_send_status(&m, PEER_B, true);                      /* another destination is independent */
    CHECK_INT(f.sent_results, 1);
    f.now += SW_CFG_SENT_TIMEOUT_MS;
    sw_mesh_tick(&m);
    CHECK_INT(f.sent_results, 2);                                  /* `sent` ok:false, tx_fail, once, at the deadline */
    CHECK_INT(f.sent_seq, seq1);
    CHECK(!f.sent_ok && f.sent_uni);
    CHECK_INT(f.sent_reason, SW_SENT_TX_FAIL);
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, NULL), SW_MESH_E_QUEUE_FULL);
    f.now = t0 + SW_CFG_STATUS_LOST_MS - 1;
    sw_mesh_tick(&m);
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, NULL), SW_MESH_E_QUEUE_FULL);   /* up to the last millisecond */
    CHECK_INT(m.cnt.tx_status_lost, 0);
    f.now = t0 + SW_CFG_STATUS_LOST_MS;
    sw_mesh_on_send_status(&m, PEER_A, true);                      /* the late ACK of the first frame: reclaimed, attributed to nothing */
    CHECK_INT(m.cnt.tx_status_lost, 1);
    CHECK_INT(m.cnt.tx_status_nomatch, 1);
    CHECK_INT(f.sent_results, 2);                                  /* no second `sent` for seq1, and none for anyone else */
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, &seq2), SW_MESH_OK);
    CHECK(seq2 != seq1);
    sw_mesh_on_send_status(&m, PEER_A, true);                      /* the second frame is acknowledged by its own status */
    CHECK_INT(f.sent_results, 3);
    CHECK_INT(f.sent_seq, seq2);
    CHECK(f.sent_ok);
    CHECK_INT(m.pend_n, 0);
    CHECK_INT(m.cnt.tx_status_timeout, 1);                         /* only the first frame ever timed out */
}

static void test_identity_regressions(void)
{
    sw_mesh_cfg_t c;
    sw_mesh_cfg_default(&c);
    sw_mesh_t m;
    fk_t f;
    uint8_t buf[SW_AIR_FRAME_MAX];
    const uint8_t data[] = "{}";
    fk_start(&f, &m, &c);
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, NULL), SW_MESH_E_NO_ID);
    sw_mesh_set_id(&m, "SELF");
    size_t n = mk_state(buf, 0, 1, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.states, 1);
    f.now += 50;
    n = mk_state(buf, 1, 2, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n); /* held under DRONE_2 */
    f.now += 50;
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 2, "NEW_ID", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(f.ids, 1);
    /* A delayed broadcast MSG from the old identity must not rename NEW_ID or deliver under its name. */
    n = mk(buf, SW_AIR_MSG, 0, 0, "DRONE_2", 0, data, 2);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK(sw_mesh_peer_find_id(&m, "NEW_ID") != NULL);
    CHECK_INT(f.ids, 1);
    CHECK_INT(f.msgs, 0);
    f.now += 100;
    fk_tick(&f, &m);
    CHECK_INT(f.states, 1); /* old identity's held payload must not be attributed to NEW_ID */
    f.now += c.peer_timeout_ms + 1;
    fk_tick(&f, &m);
    CHECK_INT(sw_mesh_peer_active_count(&m), 0);
    sw_mesh_set_id(&m, "");
    CHECK_INT(sw_mesh_send(&m, PEER_A, data, 2, NULL), SW_MESH_E_NO_ID); /* lost peer too */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "OLD_ID", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 2, "NEW_ID", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_MSG, 0, 1, "OLD_ID", 0, data, 2);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(m.cnt.rx_seq_old, 1);
    CHECK(sw_mesh_peer_find_id(&m, "NEW_ID") != NULL);
    CHECK_INT(f.ids, 1);
    CHECK_INT(f.msgs, 0);

    /* An ignored stale frame must not erase a different MAC's retained lost entry. */
    fk_start(&f, &m, &c);
    sw_mesh_set_id(&m, "SELF");
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "OLD_ID", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_B, -50, buf, n);
    f.now += c.peer_timeout_ms + 1;
    fk_tick(&f, &m);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 0, "BEFORE", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_ANNOUNCE, 0, 2, "NEW_ID", 0, NULL, 0);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    n = mk(buf, SW_AIR_MSG, 0, 1, "OLD_ID", 0, data, 2);
    sw_mesh_on_radio_rx(&m, PEER_A, -50, buf, n);
    CHECK_INT(m.cnt.rx_seq_old, 1);
    CHECK(sw_mesh_peer_find(&m, PEER_B) != NULL);
    CHECK_INT(sw_mesh_peer_total(&m), 2);
    CHECK(sw_mesh_peer_find_id(&m, "NEW_ID") != NULL);

}

void test_mesh_engine(void)
{
    test_cfg();
    test_tx();
    test_state();
    test_state_gate();
    test_size_limits();
    test_empty_id_silence();
    test_send_api();
    test_sent_results();
    test_status_lost();
    test_identity_regressions();
    test_rx();
    test_dup_id_once();
    test_lost_peers();
    test_time();

    /* set_config on a running engine: validated, applied; the peers stay */
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_mesh_t m;
    fk_t f;
    fk_start(&f, &m, &c);
    c.announce_ms = 1000;
    c.peer_timeout_ms = 5000;
    CHECK(sw_mesh_set_config(&m, &c));
    CHECK_INT(sw_mesh_config(&m)->announce_ms, 1000);
    c.channel = 99;
    CHECK(!sw_mesh_set_config(&m, &c));
    CHECK(!sw_mesh_set_config(&m, NULL));
    CHECK_INT(sw_mesh_config(&m)->announce_ms, 1000);
    CHECK_INT(sw_mesh_config(&m)->channel, 1);
}
