/* Multi-node scenarios: real sw_mesh engines on a deterministic simulated air (mesh_sim.c). */
#include <stdlib.h>
#include <string.h>

#include "mesh_sim.h"
#include "t.h"

static int count_peers_all(const sim_air_t *a, int want)
{
    int ok = 0;
    for (int i = 0; i < a->n; i++) {
        if (!a->node[i].down && (int)sw_mesh_peer_active_count(&a->node[i].m) == want) {
            ok++;
        }
    }
    return ok;
}

static void make(sim_air_t *a, int n, uint32_t seed)
{
    sim_init(a, n, seed);
}

static void start(sim_air_t *a)
{
    sim_boot_all(a);
    sim_set_ids(a);
}

/* mesh time of node i, evaluated at the current global instant */
static uint32_t mesh_now(const sim_air_t *a, int i)
{
    return sw_mesh_time_now(&a->node[i].m);
}

/* largest difference of mesh time among the live nodes in `set` (bitmask), as a signed 32-bit spread */
static int32_t spread(const sim_air_t *a, unsigned set)
{
    int32_t lo = 0, hi = 0;
    bool first = true;
    uint32_t base = 0;
    for (int i = 0; i < a->n; i++) {
        if (!(set & (1u << i))) {
            continue;
        }
        uint32_t t = mesh_now(a, i);
        if (first) {
            base = t;
            first = false;
        }
        int32_t d = (int32_t)(t - base);
        if (d < lo) lo = d;
        if (d > hi) hi = d;
    }
    return hi - lo;
}

static void scenario_discovery(void)
{
    sim_air_t a;
    make(&a, 5, 1);
    start(&a);
    sim_run(&a, 2 * a.cfg.announce_ms, 10);        /* within 2 x announce_ms everybody knows everybody */
    CHECK_INT(count_peers_all(&a, 4), 5);
    for (int i = 0; i < 5; i++) {
        CHECK_INT(a.node[i].joins, 4);
        CHECK_INT(a.node[i].leaves, 0);
        for (int j = 0; j < 5; j++) {
            if (j == i) {
                continue;
            }
            const sw_peer_t *p = sw_mesh_peer_find(&a.node[i].m, a.node[j].mac);
            CHECK(p != NULL);
            if (p != NULL) {
                char id[8] = {'D', 'R', 'O', 'N', 'E', '_', (char)('1' + j), 0};
                CHECK_STR(p->id, id);
                CHECK_INT(p->rssi_last, -50 - 4 * abs(i - j));
            }
        }
    }
    /* with a single announce lost per link the discovery would still be inside 2 x announce_ms; here: 100 % loss on one
       link for the first period, the peer is found by the second announce */
    make(&a, 3, 2);
    a.link_set[0][1] = true;
    a.link_loss[0][1] = 100;
    start(&a);
    sim_run(&a, 400, 10);
    CHECK(sw_mesh_peer_find(&a.node[1].m, a.node[0].mac) == NULL);
    a.link_set[0][1] = false;
    sim_run(&a, 700, 10);
    CHECK(sw_mesh_peer_find(&a.node[1].m, a.node[0].mac) != NULL);
}

static void scenario_routing(void)
{
    sim_air_t a;
    make(&a, 5, 3);
    start(&a);
    sim_run(&a, 1000, 10);
    const uint8_t hello[] = "hello-unicast";
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[3].mac, hello, sizeof hello, NULL), SW_MESH_OK);
    sim_run(&a, 100, 10);
    CHECK_INT(a.node[3].msgs_uni, 1);
    CHECK_INT(a.node[3].msgs_from[0], 1);
    CHECK_INT(a.node[3].last_msg_len, sizeof hello);
    CHECK(memcmp(a.node[3].last_msg, hello, sizeof hello) == 0);
    for (int i = 0; i < 5; i++) {
        if (i != 3) {
            CHECK_INT(a.node[i].msgs_uni + a.node[i].msgs_bcast, 0);   /* unicast reaches only its target */
        }
    }
    const sw_peer_t *p = sw_mesh_peer_find(&a.node[0].m, a.node[3].mac);
    CHECK_INT(p->tx_ok, 1);                                           /* the send status came back */
    CHECK_INT(p->tx_fail, 0);

    const uint8_t all[] = "to-everyone";
    CHECK_INT(sw_mesh_broadcast(&a.node[2].m, all, sizeof all, NULL), SW_MESH_OK);
    sim_run(&a, 100, 10);
    for (int i = 0; i < 5; i++) {
        CHECK_INT(a.node[i].msgs_bcast, i == 2 ? 0 : 1);               /* broadcast reaches everyone else */
    }
    CHECK_INT(a.node[4].msgs_from[2], 1);

    /* unicast to a MAC nobody has, and to a node that is switched off: the radio reports a failure */
    uint8_t ghost[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x99};
    CHECK_INT(sw_mesh_send(&a.node[0].m, ghost, hello, 4, NULL), SW_MESH_E_NO_PEER);
    a.node[3].down = true;
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[3].mac, hello, 4, NULL), SW_MESH_OK);   /* still a peer for another ~2 s */
    sim_run(&a, 100, 10);
    p = sw_mesh_peer_find(&a.node[0].m, a.node[3].mac);
    CHECK_INT(p->tx_fail, 1);
    CHECK_INT(a.node[3].msgs_uni, 1);

    /* an id change reaches everybody with the next announce; a duplicate id is reported */
    a.node[3].down = false;
    sim_run(&a, 100, 10);
    sw_mesh_set_id(&a.node[1].m, "ALPHA");
    sim_run(&a, 700, 10);
    for (int i = 0; i < 5; i++) {
        if (i != 1) {
            const sw_peer_t *q = sw_mesh_peer_find(&a.node[i].m, a.node[1].mac);
            CHECK(q != NULL);
            CHECK_STR(q->id, "ALPHA");
            CHECK(a.node[i].id_changes >= 1);
        }
    }
    sw_mesh_set_id(&a.node[4].m, "ALPHA");
    sim_run(&a, 700, 10);
    CHECK(a.node[0].dup_ids >= 1);
    CHECK(a.node[1].dup_ids >= 1);
    CHECK(a.node[4].dup_ids >= 1);
}

static void scenario_state(void)
{
    sim_air_t a;
    make(&a, 5, 4);
    start(&a);
    sim_run(&a, 1000, 10);
    for (int i = 1; i < 5; i++) {
        a.node[i].states = 0;
        a.node[i].states_from[0] = 0;
    }
    uint32_t sent0 = sw_mesh_counters(&a.node[0].m)->tx_state;
    sim_run_feeding(&a, 10000, 10, 0, 50);                       /* the Pi hands over a state every 50 ms */
    uint32_t sent = sw_mesh_counters(&a.node[0].m)->tx_state - sent0;
    CHECK(sent >= 99 && sent <= 101);                            /* 10 Hz +- 1 over 10 s */
    for (int i = 1; i < 5; i++) {
        CHECK(a.node[i].states_from[0] >= 99 && a.node[i].states_from[0] <= 101);
        CHECK_INT(a.node[i].states, a.node[i].states_from[0]);   /* only node 0 sends state */
        CHECK(a.node[i].last_state_age <= 70);                   /* feeder50ms + one serialization tick + receiver gate tick */
    }
    CHECK_INT(a.node[1].last_state_len, 8);

    /* the Pi dies: after state_max_age_ms nothing more is broadcast, and it is counted */
    sim_run(&a, 700, 10);
    int seen[5];
    for (int i = 0; i < 5; i++) {
        seen[i] = a.node[i].states;
    }
    uint32_t skips = sw_mesh_counters(&a.node[0].m)->state_stale_skips;
    sim_run(&a, 5000, 10);
    for (int i = 0; i < 5; i++) {
        CHECK_INT(a.node[i].states, seen[i]);
    }
    CHECK(sw_mesh_counters(&a.node[0].m)->state_stale_skips >= skips + 40);
    CHECK_INT(count_peers_all(&a, 4), 5);                        /* the drone is still on the air: announces go on */
    /* and when the Pi comes back the state flows again */
    sim_run_feeding(&a, 1000, 10, 0, 50);
    CHECK(a.node[2].states > seen[2] + 8);
}

/* Contract 8.2: a peer sending at 3x our rate. Node 1 allows 3 peer_state per peer per second (its own state_hz), node 0 sends
 * at 10 Hz. Jitter on the air makes some frames late. Node 2 keeps the default pace to see the gates are independent. */
static void scenario_state_gate(void)
{
    sim_air_t a;
    make(&a, 3, 21);
    start(&a);
    sw_mesh_cfg_t slow = a.cfg;
    slow.state_hz = 3;                                           /* node 1 only */
    CHECK(sw_mesh_set_config(&a.node[1].m, &slow));
    sim_run(&a, 2000, 10);
    for (int i = 0; i < 3; i++) {
        a.node[i].states = 0;
        a.node[i].states_from[0] = 0;
    }
    uint32_t sent0 = sw_mesh_counters(&a.node[0].m)->tx_state;
    sim_run_feeding(&a, 20000, 10, 0, 33);                       /* the Pi hands node 0 a new state every 33 ms */
    uint32_t sent = sw_mesh_counters(&a.node[0].m)->tx_state - sent0;
    CHECK(sent >= 195 && sent <= 205);                           /* 10 Hz over 20 s */
    CHECK(sw_mesh_counters(&a.node[1].m)->rx_state_held >= 100);          /* most states arrived inside the gate */
    CHECK(sw_mesh_counters(&a.node[1].m)->rx_state_replaced >= 50);       /* and were replaced by a newer one */
    /* at most 3 per second: 60 in 20 s (+1 for the open gate at the start), and still close to 3 per second */
    CHECK(a.node[1].states_from[0] <= 61);
    CHECK(a.node[1].states_from[0] >= 58);
    /* the held state is the newest one, delivered promptly: its age is the sender's (<= 33 ms) plus the hold (< gate + tick) */
    CHECK(a.node[1].last_state_age < 33 + 334 + 10 + 10);
    /* node 2 keeps 10 Hz: nearly all of node 0's states */
    CHECK(a.node[2].states_from[0] >= 195 && a.node[2].states_from[0] <= 205);
    CHECK_INT(a.node[1].leaves, 0);

    /* the sender at 3x our rate really gets 3x: a gate of 1 Hz gives 1 per second */
    slow.state_hz = 1;
    CHECK(sw_mesh_set_config(&a.node[1].m, &slow));
    a.node[1].states_from[0] = 0;
    sim_run_feeding(&a, 10000, 10, 0, 33);
    CHECK(a.node[1].states_from[0] >= 9 && a.node[1].states_from[0] <= 11);
}

static void scenario_reset(void)
{
    sim_air_t a;
    make(&a, 5, 5);
    start(&a);
    sim_run(&a, 1500, 10);
    CHECK_INT(count_peers_all(&a, 4), 5);

    /* long outage: the others see `leave` after the timeout, then `join` once it is back */
    uint32_t down_at = a.t;
    a.node[2].down = true;
    sim_run(&a, 1900, 10);
    CHECK_INT(a.node[0].leaves, 0);                              /* not yet */
    sim_run(&a, 400, 10);
    uint32_t leave_at = 0;
    for (int e = 0; e < a.node[0].nev; e++) {
        if (a.node[0].ev[e].kind == EV_LEAVE && sw_mac_equal(a.node[0].ev[e].mac, a.node[2].mac)) {
            leave_at = a.node[0].ev[e].at;
        }
    }
    CHECK(leave_at != 0);
    CHECK(leave_at - down_at >= a.cfg.peer_timeout_ms - a.cfg.announce_ms);       /* the last frame came up to one period before */
    CHECK(leave_at - down_at <= a.cfg.peer_timeout_ms + 30);
    for (int i = 0; i < 5; i++) {
        if (i != 2) {
            CHECK_INT(a.node[i].leaves, 1);
            CHECK_INT(sw_mesh_peer_active_count(&a.node[i].m), 3);
            const sw_peer_t *lp = sw_mesh_peer_find(&a.node[i].m, a.node[2].mac);
            CHECK(lp != NULL && lp->state == SW_PEER_LOST);       /* lost, but still listed */
            CHECK_INT(sw_mesh_peer_total(&a.node[i].m), 4);
        }
    }
    sim_boot_node(&a, 2);                                        /* back, with a restarted seq */
    sw_mesh_set_id(&a.node[2].m, "DRONE_3");
    sim_run(&a, 700, 10);
    for (int i = 0; i < 5; i++) {
        if (i != 2) {
            CHECK_INT(a.node[i].joins, 5);                       /* 4 at the start + 1 re-join */
            CHECK_INT(sw_mesh_peer_active_count(&a.node[i].m), 4);
            CHECK_INT(sw_mesh_peer_find(&a.node[i].m, a.node[2].mac)->lost, 0);
        }
    }
    CHECK_INT(sw_mesh_peer_active_count(&a.node[2].m), 4);

    /* a quick reset (inside the timeout): nobody leaves; the restarted seq is a resync, not a burst of "lost" frames */
    for (int i = 0; i < 5; i++) {
        a.node[i].leaves = 0;
    }
    sim_run_feeding(&a, 3000, 10, 1, 50);                        /* node 1 has sent a few hundred stream frames */
    uint32_t lost_before = sw_mesh_peer_find(&a.node[0].m, a.node[1].mac)->lost;
    CHECK(sw_mesh_peer_find(&a.node[0].m, a.node[1].mac)->last_seq > 20);
    sim_boot_node(&a, 1);
    sw_mesh_set_id(&a.node[1].m, "DRONE_2");
    sim_run(&a, 1500, 10);
    const sw_peer_t *p = sw_mesh_peer_find(&a.node[0].m, a.node[1].mac);
    CHECK(p != NULL);
    CHECK_INT(a.node[0].leaves, 0);
    CHECK_INT(p->seq_resyncs, 1);
    CHECK_INT(p->lost, lost_before);
}

static void scenario_loss(void)
{
    sim_air_t a;
    make(&a, 5, 6);
    a.loss_pct = 20;
    start(&a);
    for (int i = 0; i < 5; i++) {
        sw_mesh_set_state(&a.node[i].m, (const uint8_t *)"x", 1);
    }
    /* every node keeps feeding its own state so each link carries ~12 stream frames / s */
    uint8_t blob[4] = {1, 2, 3, 4};
    for (uint32_t t = 0; t < 60000; t += 10) {
        if (t % 50 == 0) {
            for (int i = 0; i < 5; i++) {
                sw_mesh_set_state(&a.node[i].m, blob, sizeof blob);
            }
        }
        sim_run(&a, 10, 10);
    }
    double sum = 0;
    int links = 0;
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            if (i == j) {
                continue;
            }
            const sw_peer_t *p = sw_mesh_peer_find(&a.node[i].m, a.node[j].mac);
            CHECK(p != NULL);
            if (p == NULL) {
                continue;
            }
            double pct = 100.0 * p->lost / (double)(p->lost + p->rx_stream);
            CHECK(pct > 15.0 && pct < 25.0);                     /* 20 % +- 5 percentage points, every link */
            sum += pct;
            links++;
        }
    }
    double mean = sum / links;
    CHECK(mean > 18.0 && mean < 22.0);
    CHECK_INT(links, 20);
    printf("  loss 20%%: mean measured %.2f%% over %d links\n", mean, links);
    for (int i = 0; i < 5; i++) {
        CHECK_INT(a.node[i].leaves, 0);                          /* 12 frames/s: a 2 s silence is impossible */
    }
}

static void scenario_timebase(void)
{
    sim_air_t a;
    make(&a, 5, 7);
    /* a follower lags its reference by the one-way latency (not compensated). The default air delay of 2..4 ms with
     * 10 ms steps would make that 10 ms per hop; here the air is 1..2 ms and the clock steps by 1 ms, as on the radio. */
    a.delay_ms = 1;
    a.jitter_ms = 1;
    /* every node has a different local clock, one is about to wrap past 2^32 */
    uint32_t offs[5] = {0, 123456, 0xFFFFF000u, 0x7FFFFFF0u, 999999999u};
    for (int i = 0; i < 5; i++) {
        a.node[i].clock_off = offs[i];
    }
    start(&a);
    sim_run(&a, 900, 1);
    CHECK(!sw_mesh_time_synced(&a.node[0].m));                   /* still inside the start-up hold */
    sim_run(&a, 1700, 1);                                       /* hold 1000 + announce + time to follow */
    for (int i = 0; i < 5; i++) {
        CHECK(sw_mesh_time_synced(&a.node[i].m));
        CHECK(sw_mac_equal(sw_mesh_time_reference(&a.node[i].m), a.node[0].mac));   /* the lowest MAC */
    }
    sim_run(&a, 4000, 1);
    int32_t sp = spread(&a, 0x1F);
    printf("  time base: spread among 5 nodes %d ms\n", (int)sp);
    CHECK(sp >= 0 && sp <= 10);
    CHECK_INT(mesh_now(&a, 0), sim_local(&a, 0));                /* the origin's offset is 0 */

    /* the reference leaves: the next lowest MAC takes over without a jump of more than one announce period */
    int32_t before1 = (int32_t)(mesh_now(&a, 1) - a.t);          /* node 1's mesh time relative to the global clock */
    int32_t before3 = (int32_t)(mesh_now(&a, 3) - a.t);
    a.node[0].down = true;
    sim_run(&a, 2400, 1);                                       /* timeout + a few announces */
    for (int i = 1; i < 5; i++) {
        CHECK(sw_mac_equal(sw_mesh_time_reference(&a.node[i].m), a.node[1].mac));
        CHECK(sw_mesh_time_synced(&a.node[i].m));
    }
    int32_t after1 = (int32_t)(mesh_now(&a, 1) - a.t);
    int32_t after3 = (int32_t)(mesh_now(&a, 3) - a.t);
    CHECK_INT(after1, before1);                                  /* the new reference keeps its time exactly */
    CHECK(abs(after3 - before3) <= (int)a.cfg.announce_ms);
    CHECK(abs(after3 - before3) <= 10);
    sp = spread(&a, 0x1E);
    CHECK(sp >= 0 && sp <= 10);

    /* the old reference comes back (lowest MAC again): it joins the running time instead of resetting it */
    int32_t swarm_off = (int32_t)(mesh_now(&a, 2) - a.t);
    sim_boot_node(&a, 0);
    sw_mesh_set_id(&a.node[0].m, "DRONE_1");
    sim_run(&a, 3000, 1);
    for (int i = 0; i < 5; i++) {
        CHECK(sw_mesh_time_synced(&a.node[i].m));
        CHECK(sw_mac_equal(sw_mesh_time_reference(&a.node[i].m), a.node[0].mac));
    }
    sp = spread(&a, 0x1F);
    CHECK(sp >= 0 && sp <= 10);
    int32_t now_off = (int32_t)(mesh_now(&a, 3) - a.t);
    CHECK(abs(now_off - swarm_off) <= 10);                       /* no jump: the swarm kept its time */

    /* a late joiner with a high MAC and an unrelated clock adopts the time */
    sim_air_t b;
    make(&b, 4, 8);
    b.delay_ms = 1;
    b.jitter_ms = 1;
    start(&b);
    b.node[3].down = true;                                       /* node 3 boots 5 s late */
    sim_run(&b, 5000, 1);
    b.node[3].clock_off = 424242;
    sim_boot_node(&b, 3);
    sw_mesh_set_id(&b.node[3].m, "DRONE_4");
    sim_run(&b, 1500, 1);
    CHECK(sw_mesh_time_synced(&b.node[3].m));
    sp = spread(&b, 0x0F);
    CHECK(sp >= 0 && sp <= 10);
}

static void scenario_misc(void)
{
    /* another swarm id on the same air: dropped and counted, never a peer */
    sim_air_t a;
    make(&a, 3, 9);
    sim_boot_all(&a);
    sim_set_ids(&a);
    sw_mesh_cfg_t other = a.cfg;
    other.swarm_id = 0x1234;
    CHECK(sw_mesh_set_config(&a.node[2].m, &other));
    sim_run(&a, 3000, 10);
    CHECK_INT(sw_mesh_peer_active_count(&a.node[0].m), 1);
    CHECK_INT(sw_mesh_peer_active_count(&a.node[1].m), 1);
    CHECK_INT(sw_mesh_peer_active_count(&a.node[2].m), 0);
    CHECK(sw_mesh_counters(&a.node[0].m)->rx_bad_swarm >= 5);
    CHECK(sw_mesh_counters(&a.node[2].m)->rx_bad_swarm >= 10);

    /* heavy reordering (jitter 10x the frame spacing): late states are dropped, nothing stalls, nobody leaves */
    make(&a, 3, 10);
    a.delay_ms = 5;
    a.jitter_ms = 250;
    start(&a);
    sim_run_feeding(&a, 20000, 10, 0, 50);
    CHECK(sw_mesh_counters(&a.node[1].m)->rx_seq_old > 0);
    CHECK(a.node[1].states_from[0] > 100);
    CHECK_INT(a.node[1].leaves, 0);

    /* the 32-bit clock wraps in the middle of the run on one node */
    make(&a, 3, 11);
    a.node[1].clock_off = 0u - 4000u - a.t;                      /* local = global + off wraps at global = start + 4 s */
    start(&a);
    sim_run_feeding(&a, 10000, 10, 0, 50);
    for (int i = 0; i < 3; i++) {
        CHECK_INT(a.node[i].leaves, 0);
        CHECK_INT(sw_mesh_peer_active_count(&a.node[i].m), 2);
    }
    CHECK(a.node[1].states_from[0] >= 90 && a.node[1].states_from[0] <= 101);
    CHECK_INT(sw_mesh_counters(&a.node[1].m)->state_stale_skips, 0);

    /* a node that is alone sends announces and nothing else; a silent air makes nothing happen */
    make(&a, 1, 12);
    start(&a);
    sim_run(&a, 5000, 10);
    CHECK_INT(sw_mesh_counters(&a.node[0].m)->tx_announce, 11);
    CHECK_INT(sw_mesh_peer_active_count(&a.node[0].m), 0);
}

static void scenario_sent_results(void)
{
    sim_air_t a;
    make(&a, 3, 31);
    start(&a);
    sim_run(&a, 1020, 10);
    uint16_t seq;
    static const uint8_t data[] = "{}";
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[1].mac, data, 2, &seq), SW_MESH_OK);
    sim_run(&a, 10, 10);
    CHECK_INT(a.node[0].sent_ok, 1);
    CHECK_INT(a.node[0].last_sent_seq, seq);
    CHECK(a.node[0].last_sent_uni);
    CHECK_INT(a.node[0].last_sent_reason, SW_SENT_NONE);
    CHECK_INT(sw_mesh_broadcast(&a.node[0].m, data, 2, &seq), SW_MESH_OK);
    sim_run(&a, 10, 10);
    CHECK_INT(a.node[0].sent_ok, 2);
    CHECK_INT(a.node[0].last_sent_seq, seq);
    CHECK(!a.node[0].last_sent_uni);
    CHECK_INT(a.node[1].msgs_bcast, 1);
    CHECK_INT(a.node[2].msgs_bcast, 1);

    /* No MAC ACK (receiver off) is different from a missing radio callback. Both produce one tx_fail. */
    a.node[1].down = true;
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[1].mac, data, 2, &seq), SW_MESH_OK);
    sim_run(&a, 10, 10);
    CHECK_INT(a.node[0].sent_fail, 1);
    CHECK_INT(a.node[0].last_sent_seq, seq);
    CHECK_INT(a.node[0].last_sent_reason, SW_SENT_TX_FAIL);
    a.node[1].down = false;
    a.drop_status[0] = true;
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[1].mac, data, 2, &seq), SW_MESH_OK);
    sim_run(&a, SW_CFG_SENT_TIMEOUT_MS - 10, 10);
    CHECK_INT(a.node[0].sent_fail, 1);
    sim_run(&a, 10, 10);
    CHECK_INT(a.node[0].sent_fail, 2);
    CHECK_INT(a.node[0].last_sent_seq, seq);
    CHECK_INT(a.node[0].last_sent_reason, SW_SENT_TX_FAIL);
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[1].mac, data, 2, NULL), SW_MESH_E_QUEUE_FULL);
    a.drop_status[0] = false;
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[2].mac, data, 2, NULL), SW_MESH_OK);
    sim_run(&a, 20, 10);
    CHECK_INT(a.node[0].sent_ok, 3); /* unaffected destination continues normally */
    sim_run(&a, 600, 10);
    CHECK_INT(a.node[0].sent_fail, 2); /* no repeated result */
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[1].mac, data, 2, NULL), SW_MESH_E_QUEUE_FULL);   /* still inside SW_CFG_STATUS_LOST_MS */
    sim_run(&a, SW_CFG_STATUS_LOST_MS, 10);                       /* ... and after it the destination is usable again (F2b 1b) */
    CHECK_INT(a.node[0].m.cnt.tx_status_lost, 1);
    CHECK_INT(sw_mesh_send(&a.node[0].m, a.node[1].mac, data, 2, &seq), SW_MESH_OK);
    sim_run(&a, 20, 10);
    CHECK_INT(a.node[0].sent_ok, 4);
    CHECK_INT(a.node[0].last_sent_seq, seq);
    CHECK_INT(a.node[0].sent_fail, 2);
}

/* F2b 1b: ONE send status that never arrives (the driver lost the callback) must not silence the destination for good. The
 * broadcast destination matters most: a node that cannot broadcast announces nothing and sends no state, so to every peer
 * it would look lost. It is out of the air for about SW_CFG_STATUS_LOST_MS and then comes back by itself. */
static void scenario_status_lost(void)
{
    sim_air_t a;
    make(&a, 3, 77);
    start(&a);
    sim_run_feeding(&a, 1500, 10, 0, 100);
    CHECK_INT(sw_mesh_peer_active_count(&a.node[1].m), 2);
    CHECK_INT(a.node[0].m.cnt.tx_status_lost, 0);
    int before = a.node[1].states_from[0];
    CHECK(before > 5);

    a.drop_status[0] = true;                                       /* the next frame of node 0 gets no status */
    sim_run_feeding(&a, 110, 10, 0, 100);
    a.drop_status[0] = false;                                      /* only that one is lost */
    int stuck = a.node[1].states_from[0];
    sim_run_feeding(&a, SW_CFG_STATUS_LOST_MS - 200, 10, 0, 100);   /* blocked: nothing from node 0 reaches the others */
    CHECK(a.node[1].states_from[0] <= stuck + 1);                  /* (one frame may already have been on the air) */
    CHECK_INT(a.node[0].m.cnt.tx_status_lost, 0);
    uint32_t pend_full = a.node[0].m.cnt.tx_pend_full;
    CHECK(pend_full > 0);                                          /* the engine refused its own frames meanwhile */

    sim_run_feeding(&a, 400, 10, 0, 100);                          /* the marker is reclaimed and node 0 is back */
    CHECK_INT(a.node[0].m.cnt.tx_status_lost, 1);
    CHECK(a.node[1].states_from[0] > stuck + 1);
    CHECK(a.node[2].states_from[0] > stuck + 1);
    CHECK_INT(a.node[1].leaves, 0);                                 /* the others never gave node 0 up (peer_timeout_ms 2000) */
    CHECK_INT(a.node[2].leaves, 0);
    CHECK_INT(sw_mesh_peer_active_count(&a.node[1].m), 2);
    sim_run_feeding(&a, 3000, 10, 0, 100);                         /* and it stays healthy: one reclaim, no more */
    CHECK_INT(a.node[0].m.cnt.tx_status_lost, 1);
    CHECK(a.node[0].m.pend_n <= 2);
    CHECK(a.node[1].states_from[0] > stuck + 20);
}

void test_mesh_sim(void)
{
    scenario_discovery();
    scenario_routing();
    scenario_sent_results();
    scenario_status_lost();
    scenario_state();
    scenario_state_gate();
    scenario_reset();
    scenario_loss();
    scenario_timebase();
    scenario_misc();
}
