/* Fuzzing of the air decoder and of sw_mesh_on_radio_rx: random bytes and mutated valid frames (bit flips,
 * truncation, extension), fixed seed, deterministic. Every input is a heap block of EXACTLY its length, so
 * AddressSanitizer reports any read past the end; UBSan reports arithmetic errors. Invariants are checked on the way.
 * `./build/run_tests fuzz [iterations]` runs only this file with a chosen iteration count (make fuzz). */
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "sw_mesh.h"
#include "mesh_cfg_f1.h"
#include "t.h"

#define SWARM 0x5357u

long fuzz_iterations = 250000;   /* per fuzzer (decoder, engine); main() may change it */

static uint32_t rng_state = 0x2545F491u;
static uint32_t rnd(void)
{
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}
static uint32_t rnd_n(uint32_t n)
{
    return rnd() % n;
}

static const char *const IDS[] = {"", "A", "DRONE_1", "DRONE_2", "DRONE_3", "X_Y_Z_0123456789", "BAD"};

/* a random but valid frame; returns its length in buf */
static size_t gen_valid(uint8_t *buf, uint16_t swarm)
{
    static const uint8_t types[] = {SW_AIR_ANNOUNCE, SW_AIR_STATE, SW_AIR_MSG, SW_AIR_RANGE_POLL, SW_AIR_RANGE_RESP,
                                    SW_AIR_RANGE_FINAL, SW_AIR_RANGE_REPORT, SW_AIR_RANGE_SCHED, 0x15, 0x1F};
    uint8_t payload[SW_AIR_PAYLOAD_MAX];
    for (size_t i = 0; i < sizeof payload; i++) {
        payload[i] = (uint8_t)rnd();
    }
    sw_air_frame_t f;
    memset(&f, 0, sizeof f);
    f.type = types[rnd_n(sizeof types)];
    f.flags = (uint8_t)rnd();
    f.seq = rnd_n(4) == 0 ? (uint16_t)rnd() : (uint16_t)(rnd_n(40));
    f.mesh_time_ms = rnd();
    f.caps = (uint16_t)rnd();
    f.age_ms = (uint16_t)rnd();
    strcpy(f.id, IDS[rnd_n(sizeof IDS / sizeof IDS[0] - 1)]);   /* the last entry is not in the valid set below */
    size_t max = f.type == SW_AIR_STATE ? SW_AIR_STATE_MAX : SW_AIR_PAYLOAD_MAX;
    uint32_t pick = rnd_n(8);
    f.len = pick == 0 ? 0 : pick == 1 ? max : rnd_n((uint32_t)max + 1);
    f.data = payload;
    int n = sw_air_encode(buf, SW_AIR_FRAME_MAX, swarm, &f);
    return n > 0 ? (size_t)n : 0;
}

/* mutate buf[0..len) in place; returns the new length (<= cap) */
static size_t mutate(uint8_t *buf, size_t len, size_t cap)
{
    switch (rnd_n(6)) {
    case 0:   /* bit flips */
        for (uint32_t k = 1 + rnd_n(4); k > 0 && len > 0; k--) {
            buf[rnd_n((uint32_t)len)] ^= (uint8_t)(1u << rnd_n(8));
        }
        break;
    case 1:   /* truncation */
        len = rnd_n((uint32_t)len + 1);
        break;
    case 2:   /* extension with random bytes (may exceed 250 on purpose) */
        for (uint32_t k = 1 + rnd_n(30); k > 0 && len < cap; k--) {
            buf[len++] = (uint8_t)rnd();
        }
        break;
    case 3:   /* a random byte replaced */
        if (len > 0) {
            buf[rnd_n((uint32_t)len)] = (uint8_t)rnd();
        }
        break;
    case 4:   /* header field attack: type, version, id_len */
        if (len > 7) {
            buf[2 + rnd_n(2)] = (uint8_t)rnd();
            if (rnd_n(2)) {
                buf[7] = (uint8_t)rnd();
            }
        }
        break;
    default:  /* completely random frame of random length */
        len = rnd_n((uint32_t)cap + 1);
        for (size_t i = 0; i < len; i++) {
            buf[i] = (uint8_t)rnd();
        }
        break;
    }
    return len;
}

static void fuzz_decoder(void)
{
    long ok = 0, bad = 0;
    for (long it = 0; it < fuzz_iterations; it++) {
        uint8_t tmp[SW_AIR_FRAME_MAX + 64];
        size_t len = gen_valid(tmp, SWARM);
        if (rnd_n(8) == 0) {
            len = rnd_n(sizeof tmp);
            for (size_t i = 0; i < len; i++) {
                tmp[i] = (uint8_t)rnd();
            }
        }
        for (uint32_t m = rnd_n(3); m > 0; m--) {
            len = mutate(tmp, len, sizeof tmp);
        }
        uint8_t *in = malloc(len > 0 ? len : 1);
        CHECK(in != NULL);
        if (in == NULL) {
            return;
        }
        memcpy(in, tmp, len);
        sw_air_frame_t g;
        sw_air_err_t e = sw_air_decode(in, len, SWARM, &g);
        if (e != SW_AIR_OK) {
            bad++;
            CHECK(e > SW_AIR_OK && e < SW_AIR_E_ARG);
            if (len < SW_AIR_HDR_MIN) {
                CHECK_INT(e, SW_AIR_E_SHORT);
            }
            if (len > SW_AIR_FRAME_MAX) {
                CHECK_INT(e, SW_AIR_E_LONG);
            }
        } else {
            ok++;
            CHECK(len >= SW_AIR_HDR_MIN && len <= SW_AIR_FRAME_MAX);
            CHECK(sw_air_type_valid(g.type));
            CHECK(g.len <= SW_AIR_PAYLOAD_MAX);
            CHECK(g.len == 0 || (g.data >= in + SW_AIR_HDR_MIN && g.data + g.len <= in + len));
            CHECK(sw_air_id_valid(g.id));
            if (g.len > 0) {
                volatile uint8_t sink = g.data[0] ^ g.data[g.len - 1];   /* the pointer must be readable */
                (void)sink;
            }
            /* decode -> encode reproduces the input exactly (the codec has one canonical form) */
            uint8_t out[SW_AIR_FRAME_MAX];
            int n = sw_air_encode(out, sizeof out, SWARM, &g);
            CHECK_INT(n, len);
            CHECK(n > 0 && memcmp(out, in, len) == 0);
        }
        free(in);
        if (t_failures > 20) {
            return;
        }
    }
    printf("  decoder: %ld inputs, %ld valid, %ld rejected\n", fuzz_iterations, ok, bad);
    CHECK(ok > fuzz_iterations / 20);       /* the fuzzer does reach the valid paths */
    CHECK(bad > fuzz_iterations / 20);
}

/* ---- engine under fuzz ---- */
typedef struct {
    uint32_t now;
    uint8_t  mac[SW_MAC_LEN];
    uint32_t sends, events;
    unsigned send_fail_pct;
} fz_t;

static bool z_send(void *c, const uint8_t *dst, const uint8_t *buf, size_t len)
{
    fz_t *z = c;
    z->sends++;
    sw_air_frame_t f;
    CHECK_INT(sw_air_decode(buf, len, SWARM, &f), SW_AIR_OK);          /* whatever the engine puts on air must decode */
    (void)dst;
    return rnd_n(100) >= z->send_fail_pct;
}
static uint32_t z_now(void *c) { return ((fz_t *)c)->now; }
static void z_mac(void *c, uint8_t *out) { memcpy(out, ((fz_t *)c)->mac, SW_MAC_LEN); }
static const sw_mesh_hal_t ZHAL = {z_send, z_now, z_mac};

static void touch(const uint8_t *p, size_t n)
{
    volatile uint8_t acc = 0;
    for (size_t i = 0; i < n; i++) {
        acc ^= p[i];
    }
    (void)acc;
}
static void z_join(void *c, const sw_peer_t *p) { fz_t *z = c; z->events++; CHECK(sw_air_id_valid(p->id)); }
static void z_leave(void *c, const sw_peer_t *p) { fz_t *z = c; z->events++; CHECK(p->used); }
static void z_id(void *c, const sw_peer_t *p, const char *old) { fz_t *z = c; z->events++; CHECK(sw_air_id_valid(p->id)); CHECK(sw_air_id_valid(old)); }
static void z_msg(void *c, const uint8_t *src, bool u, uint16_t s, const uint8_t *pl, size_t n, int8_t r)
{
    fz_t *z = c; z->events++; (void)src; (void)u; (void)s; (void)r;
    CHECK(n <= SW_AIR_PAYLOAD_MAX);
    touch(pl, n);
}
static void z_state(void *c, const uint8_t *src, uint16_t a, const uint8_t *b, size_t n, int8_t r)
{
    fz_t *z = c; z->events++; (void)src; (void)a; (void)r;
    CHECK(n <= SW_AIR_STATE_MAX);
    touch(b, n);
}
static void z_dup(void *c, const uint8_t *src, const char *id) { fz_t *z = c; z->events++; (void)src; CHECK(sw_air_id_valid(id)); }
static void z_sent(void *c, uint16_t seq, bool uni, bool ok, sw_sent_reason_t reason)
{
    fz_t *z = c;
    z->events++;
    (void)seq;
    (void)uni;
    CHECK_INT(reason, ok ? SW_SENT_NONE : SW_SENT_TX_FAIL);
}
static const sw_mesh_sink_t ZSINK = {z_join, z_leave, z_id, z_msg, z_state, z_dup, z_sent};

static void check_table(const sw_mesh_t *m)
{
    unsigned used = 0, active = 0;
    for (unsigned i = 0; i < SW_PEERS_MAX; i++) {
        const sw_peer_t *p = &m->peers.e[i];
        if (p->used) {
            used++;
            CHECK(p->state == SW_PEER_ACTIVE || p->state == SW_PEER_LOST);
            CHECK(sw_air_id_valid(p->id));
            CHECK(!sw_mac_equal(p->mac, m->own));
            if (p->state == SW_PEER_ACTIVE) {
                active++;
                /* contract 8.3: two ACTIVE peers never share an id (the second one is ignored) */
                for (unsigned j = i + 1; j < SW_PEERS_MAX; j++) {
                    const sw_peer_t *q = &m->peers.e[j];
                    CHECK(!(q->used && q->state == SW_PEER_ACTIVE && p->id[0] != '\0' && strcmp(p->id, q->id) == 0));
                }
            }
        }
    }
    CHECK_INT(used, m->peers.count);
    CHECK_INT(active, m->peers.active);
    CHECK(m->peers.count <= SW_PEERS_MAX);
    CHECK(m->pend_n <= SW_CFG_PENDING_MAX);
    CHECK_INT(sw_mesh_time_now(m) - z_now(m->hctx), (uint32_t)sw_mesh_time_offset_ms(m));
    CHECK_INT(sw_mesh_peer_total(m), used);
    CHECK_INT(sw_mesh_peer_active_count(m), active);
    for (unsigned i = 0; i < used; i++) {
        CHECK(sw_mesh_peer_at(m, i) != NULL);
    }
    CHECK(sw_mesh_peer_at(m, used) == NULL);
}

static void fuzz_engine(void)
{
    fz_t z;
    memset(&z, 0, sizeof z);
    z.now = 0xFFFFF000u;                       /* the clock wraps during the run */
    uint8_t own[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x50};
    memcpy(z.mac, own, SW_MAC_LEN);
    sw_mesh_cfg_t cfg;
    cfg_f1(&cfg);
    sw_mesh_t m;
    CHECK(sw_mesh_init(&m, &cfg, &ZHAL, &z, &ZSINK, &z));
    sw_mesh_set_id(&m, "DRONE_9");

    uint8_t macs[24][SW_MAC_LEN];                 /* more MACs than table slots: the table fills up */
    for (int i = 0; i < 24; i++) {
        uint8_t mac[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, (uint8_t)(0x10 + i)};
        memcpy(macs[i], mac, SW_MAC_LEN);
    }
    memcpy(macs[23], own, SW_MAC_LEN);            /* ours: ignored */
    memset(macs[22], 0xFF, SW_MAC_LEN);           /* a broadcast "source": still just a MAC to the engine */

    unsigned long rx_calls = 0;
    for (long it = 0; it < fuzz_iterations; it++) {
        z.now += rnd_n(8) == 0 ? rnd_n(5000) : rnd_n(60);
        uint8_t tmp[SW_AIR_FRAME_MAX + 64];
        size_t len = gen_valid(tmp, rnd_n(50) == 0 ? 0x1111u : SWARM);
        if (rnd_n(2)) {
            len = mutate(tmp, len, sizeof tmp);
        }
        uint8_t *in = malloc(len > 0 ? len : 1);
        CHECK(in != NULL);
        if (in == NULL) {
            return;
        }
        memcpy(in, tmp, len);
        rx_calls++;
        sw_mesh_on_radio_rx(&m, macs[rnd_n(24)], (int8_t)rnd(), in, len);
        free(in);

        switch (rnd_n(12)) {
        case 0: sw_mesh_tick(&m); break;
        case 1: sw_mesh_tick(&m); sw_mesh_tick(&m); break;
        case 2: {
            uint8_t blob[SW_AIR_STATE_MAX];
            memset(blob, (int)rnd(), sizeof blob);
            sw_mesh_set_state(&m, blob, rnd_n(SW_AIR_STATE_MAX + 2));
            break;
        }
        case 3: {
            uint8_t pl[SW_AIR_PAYLOAD_MAX + 2];
            memset(pl, (int)rnd(), sizeof pl);
            (void)sw_mesh_send(&m, macs[rnd_n(24)], pl, rnd_n(SW_AIR_PAYLOAD_MAX + 2), NULL);
            break;
        }
        case 4: {
            uint8_t pl[SW_AIR_PAYLOAD_MAX + 2];
            memset(pl, (int)rnd(), sizeof pl);
            (void)sw_mesh_broadcast(&m, pl, rnd_n(SW_AIR_PAYLOAD_MAX + 2), NULL);
            break;
        }
        case 5: sw_mesh_on_send_status(&m, macs[rnd_n(24)], rnd_n(2) != 0); break;
        case 6: sw_mesh_set_id(&m, IDS[rnd_n(sizeof IDS / sizeof IDS[0])]); break;
        case 7: z.send_fail_pct = rnd_n(2) ? 0u : rnd_n(100); break;
        case 8: {
            sw_mesh_cfg_t c2 = cfg;
            c2.announce_ms = 200 + rnd_n(2000);
            c2.peer_timeout_ms = 2 * c2.announce_ms + rnd_n(3000);
            if (c2.peer_timeout_ms < SW_CFG_TIMEOUT_MS_MIN) {
                c2.peer_timeout_ms = SW_CFG_TIMEOUT_MS_MIN;
            }
            if (c2.peer_timeout_ms > SW_CFG_TIMEOUT_MS_MAX) {
                c2.peer_timeout_ms = SW_CFG_TIMEOUT_MS_MAX;
            }
            c2.state_hz = (uint8_t)(1 + rnd_n(10));
            c2.state_max_age_ms = 100 + rnd_n(2000);
            c2.tx_requires_id = rnd_n(2) != 0;
            c2.seq_reorder_win = (uint8_t)rnd_n(32);
            c2.timebase_smooth_shift = (uint8_t)rnd_n(7);
            CHECK(sw_mesh_set_config(&m, &c2));
            break;
        }
        default: break;
        }
        if (it % 97 == 0) {
            check_table(&m);
            (void)sw_mesh_time_now(&m);
            (void)sw_mesh_time_synced(&m);
            CHECK(sw_mesh_time_reference(&m) != NULL);
        }
        if (it % 50000 == 49999) {                         /* a node reset in the middle */
            CHECK(sw_mesh_init(&m, &cfg, &ZHAL, &z, &ZSINK, &z));
            sw_mesh_set_id(&m, "DRONE_9");
        }
        if (t_failures > 20) {
            return;
        }
    }
    check_table(&m);
    const sw_mesh_counters_t *k = sw_mesh_counters(&m);
    (void)k;
    printf("  engine: %ld rx calls, %u frames sent, %u sink events, %u peers at the end\n", fuzz_iterations,
           (unsigned)z.sends, (unsigned)z.events, sw_mesh_peer_active_count(&m));
    CHECK(z.events > 1000);
    CHECK(z.sends > 1000);
    (void)rx_calls;
}

/* the counters add up: every call to on_radio_rx lands in exactly one class (fresh engine, no resets) */
static void fuzz_accounting(void)
{
    fz_t z;
    memset(&z, 0, sizeof z);
    z.now = 5000;
    uint8_t own[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x50};
    memcpy(z.mac, own, SW_MAC_LEN);
    sw_mesh_cfg_t cfg;
    cfg_f1(&cfg);
    sw_mesh_t m;
    CHECK(sw_mesh_init(&m, &cfg, &ZHAL, &z, &ZSINK, &z));
    long calls = 100000;
    for (long it = 0; it < calls; it++) {
        z.now += rnd_n(30);
        uint8_t tmp[SW_AIR_FRAME_MAX + 64];
        size_t len = gen_valid(tmp, SWARM);
        len = mutate(tmp, len, sizeof tmp);
        uint8_t mac[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, (uint8_t)(0x10 + rnd_n(30))};
        sw_mesh_on_radio_rx(&m, mac, -40, tmp, len);
        if (it % 16 == 0) {
            sw_mesh_tick(&m);
        }
    }
    const sw_mesh_counters_t *k = sw_mesh_counters(&m);
    unsigned long sum = (unsigned long)k->rx_ok + k->rx_own + k->rx_bad_len + k->rx_bad_swarm + k->rx_bad_version +
                        k->rx_bad_type + k->rx_bad_id + k->rx_bad_payload + k->rx_peers_full + k->rx_dup_id;
    CHECK_INT(sum, calls);
    CHECK(k->rx_peers_full > 0);
    CHECK(k->peer_joins > 0 && k->peer_leaves > 0);
    CHECK(k->rx_seq_dup + k->rx_seq_old > 0);
}

void test_mesh_fuzz(void)
{
    clock_t t0 = clock();
    fuzz_decoder();
    fuzz_engine();
    fuzz_accounting();
    printf("  fuzz: %ld + %ld + 100000 iterations in %.2f s\n", fuzz_iterations, fuzz_iterations,
           (double)(clock() - t0) / CLOCKS_PER_SEC);
}
