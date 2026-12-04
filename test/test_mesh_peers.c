/* sw_peers: the peer table. */
#include <string.h>

#include "sw_peers.h"
#include "mesh_cfg_f1.h"
#include "t.h"

static void mac_of(uint8_t m[SW_MAC_LEN], int i)
{
    uint8_t v[SW_MAC_LEN] = {0x02, 0, 0, 0, (uint8_t)(i >> 8), (uint8_t)i};
    memcpy(m, v, SW_MAC_LEN);
}

static sw_peers_rx_t rx(sw_peers_t *t, const sw_mesh_cfg_t *c, int who, int8_t rssi, uint32_t now, bool stream, uint16_t seq, bool *ok)
{
    uint8_t m[SW_MAC_LEN];
    sw_peers_rx_t r;
    mac_of(m, who);
    bool k = sw_peers_rx(t, c, m, rssi, now, stream, seq, &r);
    if (ok != NULL) {
        *ok = k;
    }
    return r;
}

static int g_leaves;
static uint8_t g_left_mac5;
static void on_leave(void *ctx, const sw_peer_t *p)
{
    (void)ctx;
    g_leaves++;
    g_left_mac5 = p->mac[5];
}

void test_mesh_peers(void)
{
    sw_mesh_cfg_t c;
    cfg_f1(&c);
    sw_peers_t t;
    bool ok;

    /* join, refresh */
    sw_peers_init(&t);
    sw_peers_rx_t r = rx(&t, &c, 1, -60, 1000, true, 10, &ok);
    CHECK(ok && r.joined && r.peer != NULL);
    CHECK_INT(t.count, 1);
    CHECK_INT(r.peer->first_seen_ms, 1000);
    CHECK_INT(r.peer->last_seen_ms, 1000);
    CHECK_INT(r.seq, SW_SEQ_ACCEPT);
    r = rx(&t, &c, 1, -62, 1200, true, 11, &ok);
    CHECK(ok && !r.joined);
    CHECK_INT(t.count, 1);
    CHECK_INT(r.peer->first_seen_ms, 1000);
    CHECK_INT(r.peer->last_seen_ms, 1200);
    CHECK_INT(r.peer->rx_frames, 2);
    CHECK_INT(r.peer->rx_stream, 2);

    /* leave exactly at the timeout boundary: silent for MORE than timeout_ms (2000) */
    g_leaves = 0;
    CHECK_INT(sw_peers_expire(&t, 1200 + 1999, 2000, on_leave, NULL), 0);
    CHECK_INT(sw_peers_expire(&t, 1200 + 2000, 2000, on_leave, NULL), 0);
    CHECK_INT(t.count, 1);
    CHECK_INT(sw_peers_expire(&t, 1200 + 2001, 2000, on_leave, NULL), 1);
    CHECK_INT(g_leaves, 1);
    CHECK_INT(g_left_mac5, 1);
    /* the peer is LOST, not forgotten: it stays in the table with its statistics */
    CHECK_INT(t.count, 1);
    CHECK_INT(t.active, 0);
    uint8_t m1[SW_MAC_LEN];
    mac_of(m1, 1);
    CHECK(sw_peers_find(&t, m1) != NULL);
    CHECK_INT(sw_peers_find(&t, m1)->state, SW_PEER_LOST);
    CHECK_INT(sw_peers_find(&t, m1)->rx_frames, 2);
    CHECK(sw_peers_lowest_mac(&t) == NULL);                    /* only active peers count for the time base */
    CHECK_INT(sw_peers_expire(&t, 99999, 2000, on_leave, NULL), 0);   /* a lost peer is not lost twice */
    CHECK_INT(g_leaves, 1);

    /* heard again: ACTIVE again with fresh counters (joined + revived), no second entry */
    r = rx(&t, &c, 1, -70, 9000, true, 500, &ok);
    CHECK(ok && r.joined && r.revived);
    CHECK_INT(t.count, 1);
    CHECK_INT(t.active, 1);
    CHECK_INT(r.peer->state, SW_PEER_ACTIVE);
    CHECK_INT(r.peer->rx_frames, 1);
    CHECK_INT(r.peer->lost, 0);
    CHECK_INT(r.peer->first_seen_ms, 9000);
    r = rx(&t, &c, 1, -70, 9100, true, 501, &ok);
    CHECK(ok && !r.joined && !r.revived);

    /* a clock wrap in the middle of the timeout window */
    sw_peers_init(&t);
    rx(&t, &c, 2, -50, 0xFFFFFF00u, false, 0, NULL);
    CHECK_INT(sw_peers_expire(&t, 0xFFFFFF00u + 2000u, 2000, NULL, NULL), 0);   /* now == 0x6D0 after the wrap */
    CHECK_INT(sw_peers_expire(&t, 0xFFFFFF00u + 2001u, 2000, NULL, NULL), 1);
    sw_peers_init(&t);
    rx(&t, &c, 2, -50, 5000, false, 0, NULL);
    CHECK_INT(sw_peers_expire(&t, 4000, 2000, NULL, NULL), 0);                 /* a clock that went backwards: not expired */

    /* id change */
    sw_peers_init(&t);
    r = rx(&t, &c, 3, -50, 0, true, 0, NULL);
    char old[SW_ID_MAX + 1];
    CHECK(sw_peers_set_id(r.peer, "DRONE_3", old));
    CHECK_STR(old, "");
    CHECK_STR(r.peer->id, "DRONE_3");
    CHECK(!sw_peers_set_id(r.peer, "DRONE_3", old));
    CHECK(sw_peers_set_id(r.peer, "DRONE_33", old));
    CHECK_STR(old, "DRONE_3");
    CHECK(sw_peers_set_id(r.peer, "", NULL));
    CHECK_STR(r.peer->id, "");
    CHECK(!sw_peers_set_id(r.peer, "", NULL));
    CHECK(sw_peers_set_id(r.peer, "ABCDEFGHIJKLMNOP", NULL));
    CHECK_STR(r.peer->id, "ABCDEFGHIJKLMNOP");
    uint8_t m3[SW_MAC_LEN], m4[SW_MAC_LEN];
    mac_of(m3, 3);
    mac_of(m4, 4);
    CHECK(sw_peers_find_id(&t, "ABCDEFGHIJKLMNOP", NULL, false) != NULL);
    CHECK(sw_peers_find_id(&t, "ABCDEFGHIJKLMNOP", m3, false) == NULL);       /* `except` skips the owner */
    CHECK(sw_peers_find_id(&t, "ABCDEFGHIJKLMNOP", m4, false) != NULL);
    CHECK(sw_peers_find_id(&t, "", NULL, false) == NULL);
    CHECK(sw_peers_find_id(&t, "NOPE", NULL, false) == NULL);
    /* active_only skips a lost holder; drop_lost_id forgets it (a new board takes the id over) */
    CHECK_INT(sw_peers_expire(&t, 99999, 2000, NULL, NULL), 1);
    CHECK(sw_peers_find_id(&t, "ABCDEFGHIJKLMNOP", NULL, false) != NULL);
    CHECK(sw_peers_find_id(&t, "ABCDEFGHIJKLMNOP", NULL, true) == NULL);
    CHECK_INT(sw_peers_drop_lost_id(&t, "", NULL), 0);
    CHECK_INT(sw_peers_drop_lost_id(&t, "NOPE", NULL), 0);
    CHECK_INT(sw_peers_drop_lost_id(&t, "ABCDEFGHIJKLMNOP", m3), 0);        /* `except`: the owner's own entry stays */
    CHECK_INT(t.count, 1);
    CHECK_INT(sw_peers_drop_lost_id(&t, "ABCDEFGHIJKLMNOP", m4), 1);
    CHECK_INT(t.count, 0);
    CHECK_INT(t.active, 0);
    r = rx(&t, &c, 3, -50, 0, true, 0, NULL);                              /* an ACTIVE entry with the id is never dropped */
    sw_peers_set_id(r.peer, "KEEP", NULL);
    CHECK_INT(sw_peers_drop_lost_id(&t, "KEEP", m4), 0);
    CHECK_INT(t.count, 1);

    /* full table of ACTIVE peers: the new MAC is ignored, nobody is evicted, a counter goes up */
    sw_peers_init(&t);
    for (int i = 1; i <= SW_PEERS_MAX; i++) {
        r = rx(&t, &c, i, -50, 100u * (unsigned)i, true, 0, &ok);
        CHECK(ok && r.joined);
    }
    CHECK_INT(t.count, SW_PEERS_MAX);
    CHECK_INT(t.active, SW_PEERS_MAX);
    r = rx(&t, &c, 99, -40, 1700, true, 0, &ok);
    CHECK(!ok && r.peer == NULL);
    CHECK_INT(t.full_drops, 1);
    CHECK_INT(t.count, SW_PEERS_MAX);
    for (int i = 1; i <= SW_PEERS_MAX; i++) {
        uint8_t mm[SW_MAC_LEN];
        mac_of(mm, i);
        CHECK(sw_peers_find(&t, mm) != NULL);
    }
    CHECK_INT(sw_peers_nth(&t, 0)->mac[5], 1);
    CHECK_INT(sw_peers_nth(&t, 15)->mac[5], 16);
    CHECK(sw_peers_nth(&t, 16) == NULL);
    r = rx(&t, &c, 5, -40, 1701, true, 1, &ok);              /* an existing peer is still served when full */
    CHECK(ok && !r.joined);
    /* a full table with LOST peers: the OLDEST lost entry is reused, active ones are never evicted */
    g_leaves = 0;
    rx(&t, &c, 3, -40, 2000, true, 1, NULL);                 /* peers 3 and 5 are fresh; 1, 2, 4 ... are old */
    CHECK_INT(sw_peers_expire(&t, 2000, 450, on_leave, NULL), 13);   /* silent for more than 450 ms: all but 3, 5, 15 and 16 */
    CHECK_INT(t.active, 3);
    CHECK_INT(t.count, SW_PEERS_MAX);
    r = rx(&t, &c, 99, -40, 2001, true, 0, &ok);
    CHECK(ok && r.joined && !r.revived);
    CHECK_INT(t.count, SW_PEERS_MAX);
    CHECK_INT(t.active, 4);
    uint8_t mm1[SW_MAC_LEN], mm2[SW_MAC_LEN];
    mac_of(mm1, 1);
    mac_of(mm2, 2);
    CHECK(sw_peers_find(&t, mm1) == NULL);                   /* entry 1 was the oldest (last seen at 100): it went */
    CHECK(sw_peers_find(&t, mm2) != NULL);                   /* entry 2 is lost too, but younger: it stays */
    CHECK_INT(sw_peers_find(&t, mm2)->state, SW_PEER_LOST);
    r = rx(&t, &c, 98, -40, 2002, true, 0, &ok);
    CHECK(ok && r.joined);
    CHECK(sw_peers_find(&t, mm2) == NULL);                   /* now entry 2 is the oldest lost one */
    for (int i = 3; i <= SW_PEERS_MAX; i++) {                /* every other peer is still in the table */
        uint8_t mm[SW_MAC_LEN];
        mac_of(mm, i);
        CHECK(sw_peers_find(&t, mm) != NULL);
    }
    /* all active again (no lost entry left to reuse): a new MAC is dropped */
    for (int i = 3; i <= SW_PEERS_MAX; i++) {
        rx(&t, &c, i, -40, 2003, true, 0, NULL);
    }
    CHECK_INT(t.active, SW_PEERS_MAX);
    r = rx(&t, &c, 97, -40, 2004, true, 0, &ok);
    CHECK(!ok);

    /* lowest MAC, nth over holes */
    sw_peers_init(&t);
    CHECK(sw_peers_lowest_mac(&t) == NULL);
    rx(&t, &c, 7, -50, 0, false, 0, NULL);
    rx(&t, &c, 3, -50, 0, false, 0, NULL);
    rx(&t, &c, 9, -50, 0, false, 0, NULL);
    CHECK_INT(sw_peers_lowest_mac(&t)[5], 3);
    CHECK_INT(sw_peers_nth(&t, 1)->mac[5], 3);
    sw_peers_expire(&t, 5000, 2000, NULL, NULL);
    CHECK(sw_peers_nth(&t, 0) != NULL);                      /* lost peers stay listed ... */
    CHECK_INT(sw_peers_nth(&t, 0)->state, SW_PEER_LOST);
    CHECK(sw_peers_lowest_mac(&t) == NULL);                  /* ... but are not time reference candidates */
    rx(&t, &c, 9, -50, 5001, false, 0, NULL);
    CHECK_INT(sw_peers_lowest_mac(&t)[5], 9);

    /* unicast tx status */
    sw_peers_init(&t);
    rx(&t, &c, 6, -50, 0, false, 0, NULL);
    uint8_t m6[SW_MAC_LEN], m7[SW_MAC_LEN];
    mac_of(m6, 6);
    mac_of(m7, 7);
    CHECK(sw_peers_tx_status(&t, m6, true));
    CHECK(sw_peers_tx_status(&t, m6, true));
    CHECK(sw_peers_tx_status(&t, m6, false));
    CHECK(!sw_peers_tx_status(&t, m7, true));
    CHECK_INT(sw_peers_find(&t, m6)->tx_ok, 2);
    CHECK_INT(sw_peers_find(&t, m6)->tx_fail, 1);
    CHECK(sw_peers_lookup(&t, m6) == sw_peers_find(&t, m6));
    CHECK(sw_peers_lookup(&t, m7) == NULL);

    /* ---- sequence tracking ---- */
    sw_peers_init(&t);
    uint8_t mm[SW_MAC_LEN];
    mac_of(mm, 1);
    uint16_t seqs1[] = {100, 101, 102, 105, 106};            /* 103 and 104 lost */
    for (size_t i = 0; i < 5; i++) {
        r = rx(&t, &c, 1, -50, 0, true, seqs1[i], NULL);
        CHECK_INT(r.seq, SW_SEQ_ACCEPT);
    }
    CHECK_INT(r.peer->lost, 2);
    CHECK_INT(r.peer->rx_stream, 5);
    r = rx(&t, &c, 1, -50, 0, true, 106, NULL);              /* duplicate */
    CHECK_INT(r.seq, SW_SEQ_DUP);
    CHECK_INT(r.peer->seq_dups, 1);
    CHECK_INT(r.peer->rx_stream, 5);
    CHECK_INT(r.peer->rx_frames, 6);
    r = rx(&t, &c, 1, -50, 0, true, 104, NULL);              /* a late frame: older than the last, within the window */
    CHECK_INT(r.seq, SW_SEQ_OLD);
    CHECK_INT(r.peer->seq_old, 1);
    CHECK_INT(r.peer->lost, 1);                              /* 104 did arrive: no longer lost */
    CHECK_INT(r.peer->rx_stream, 6);
    r = rx(&t, &c, 1, -50, 0, true, 104, NULL);              /* the same late frame twice: a duplicate */
    CHECK_INT(r.seq, SW_SEQ_DUP);
    CHECK_INT(r.peer->lost, 1);
    r = rx(&t, &c, 1, -50, 0, true, 105, NULL);              /* 105 was received before */
    CHECK_INT(r.seq, SW_SEQ_DUP);
    r = rx(&t, &c, 1, -50, 0, true, 107, NULL);              /* the stream goes on from 106 */
    CHECK_INT(r.seq, SW_SEQ_ACCEPT);
    CHECK_INT(r.peer->lost, 1);                              /* 103 is still missing */
    CHECK_INT(r.peer->seq_bits, 0xEFu);                      /* 107..100 seen except 103 (bit 4) */
    r = rx(&t, &c, 1, -50, 0, false, 5000, NULL);            /* a unicast/ranging frame does not touch the stream */
    CHECK_INT(r.seq, SW_SEQ_NONE);
    CHECK_INT(r.peer->last_seq, 107);
    CHECK_INT(r.peer->lost, 1);

    /* u16 wrap, no false loss */
    sw_peers_init(&t);
    uint16_t seqs2[] = {65533, 65534, 65535, 0, 1};
    for (size_t i = 0; i < 5; i++) {
        r = rx(&t, &c, 1, -50, 0, true, seqs2[i], NULL);
    }
    CHECK_INT(r.peer->lost, 0);
    CHECK_INT(r.peer->seq_resyncs, 0);
    r = rx(&t, &c, 1, -50, 0, true, 4, NULL);                /* 2 and 3 lost, across the wrap boundary already passed */
    CHECK_INT(r.peer->lost, 2);
    sw_peers_init(&t);
    rx(&t, &c, 1, -50, 0, true, 65534, NULL);
    r = rx(&t, &c, 1, -50, 0, true, 2, NULL);                /* 65535, 0, 1 lost */
    CHECK_INT(r.peer->lost, 3);

    /* sender reboot: its seq restarts at 0 while we are at 3000 (inside the timeout, so we still know it) */
    sw_peers_init(&t);
    rx(&t, &c, 1, -50, 0, true, 3000, NULL);
    r = rx(&t, &c, 1, -50, 0, true, 0, NULL);
    CHECK_INT(r.seq, SW_SEQ_ACCEPT);
    CHECK_INT(r.peer->seq_resyncs, 1);
    CHECK_INT(r.peer->lost, 0);                              /* a restart is not loss */
    r = rx(&t, &c, 1, -50, 0, true, 1, NULL);
    CHECK_INT(r.peer->lost, 0);
    CHECK_INT(r.peer->rx_stream, 3);
    /* a big forward jump is a resync too, not 40000 lost frames */
    r = rx(&t, &c, 1, -50, 0, true, 40000, NULL);
    CHECK_INT(r.peer->lost, 0);
    CHECK_INT(r.peer->seq_resyncs, 2);
    /* the gap limit: exactly seq_gap_max counts as loss, one more is a resync */
    r = rx(&t, &c, 1, -50, 0, true, (uint16_t)(40000 + c.seq_gap_max), NULL);
    CHECK_INT(r.peer->lost, (long)c.seq_gap_max - 1);
    CHECK_INT(r.peer->seq_resyncs, 2);
    uint16_t cur = (uint16_t)(40000 + c.seq_gap_max);
    uint32_t lost_before = r.peer->lost;
    r = rx(&t, &c, 1, -50, 0, true, (uint16_t)(cur + c.seq_gap_max + 1), NULL);
    CHECK_INT(r.peer->lost, lost_before);
    CHECK_INT(r.peer->seq_resyncs, 3);
    /* the reorder window: 8 behind is "old", 9 behind is a resync */
    cur = r.peer->last_seq;
    r = rx(&t, &c, 1, -50, 0, true, (uint16_t)(cur - 8), NULL);
    CHECK_INT(r.seq, SW_SEQ_OLD);
    r = rx(&t, &c, 1, -50, 0, true, (uint16_t)(cur - 9), NULL);
    CHECK_INT(r.seq, SW_SEQ_ACCEPT);
    CHECK_INT(r.peer->seq_resyncs, 4);
    /* window 0: nothing is "old", a step back is a resync */
    c.seq_reorder_win = 0;
    sw_peers_init(&t);
    rx(&t, &c, 1, -50, 0, true, 50, NULL);
    r = rx(&t, &c, 1, -50, 0, true, 49, NULL);
    CHECK_INT(r.seq, SW_SEQ_ACCEPT);
    CHECK_INT(r.peer->seq_resyncs, 1);
    cfg_f1(&c);

    /* ---- RSSI smoothing (alpha 1/4) ---- */
    sw_peers_init(&t);
    r = rx(&t, &c, 1, -60, 0, false, 0, NULL);
    CHECK_INT(r.peer->rssi_last, -60);
    CHECK_INT(r.peer->rssi_avg, -60);                        /* the first sample is taken as is */
    r = rx(&t, &c, 1, -40, 0, false, 0, NULL);
    CHECK_INT(r.peer->rssi_last, -40);
    CHECK_INT(r.peer->rssi_avg, -55);                        /* -60 + (-40 - -60)/4 */
    for (int i = 0; i < 60; i++) {
        r = rx(&t, &c, 1, -40, 0, false, 0, NULL);
    }
    CHECK(r.peer->rssi_avg >= -41 && r.peer->rssi_avg <= -40);   /* converges (integer truncation leaves < 1 dB) */
    int prev = r.peer->rssi_avg;
    r = rx(&t, &c, 1, -90, 0, false, 0, NULL);               /* one outlier moves the average by a quarter */
    CHECK(r.peer->rssi_avg < prev && r.peer->rssi_avg > -60);
    c.rssi_smooth_shift = 0;                                 /* shift 0: average follows the last sample */
    r = rx(&t, &c, 1, -77, 0, false, 0, NULL);
    CHECK_INT(r.peer->rssi_avg, -77);
    cfg_f1(&c);
    sw_peers_init(&t);                                       /* extremes do not overflow */
    r = rx(&t, &c, 1, -128, 0, false, 0, NULL);
    CHECK_INT(r.peer->rssi_avg, -128);
    r = rx(&t, &c, 1, 127, 0, false, 0, NULL);
    CHECK(r.peer->rssi_avg > -128 && r.peer->rssi_avg < 127);
    for (int i = 0; i < 100; i++) {
        r = rx(&t, &c, 1, 127, 0, false, 0, NULL);
    }
    CHECK(r.peer->rssi_avg >= 126);
    c.rssi_smooth_shift = 6;
    r = rx(&t, &c, 1, -128, 0, false, 0, NULL);
    CHECK(r.peer->rssi_avg > 100);
    cfg_f1(&c);
    sw_peers_init(&t);                                       /* positive average rounds like the negative one */
    rx(&t, &c, 1, 10, 0, false, 0, NULL);
    r = rx(&t, &c, 1, 11, 0, false, 0, NULL);
    CHECK_INT(r.peer->rssi_avg, 10);
}
