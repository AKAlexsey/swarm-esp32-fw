/* Mesh engine: discovery, peer table, state/message exchange, time base. Pure C11, no ESP-IDF, no allocation.
 * Hardware access goes through sw_mesh_hal_t, results come out through sw_mesh_sink_t, so the same code runs
 * on the ESP32 (ESP-NOW glue, a later task) and in the host tests and multi-node simulator.
 *
 * Threading: not thread-safe. One task owns the engine and calls on_radio_rx / on_send_status / tick / the API.
 * The sink callbacks run inside on_radio_rx / tick and must NOT call back into the engine.
 * Time: all values are the HAL's local ms clock (wraps at 2^32; handled).
 * tick() is safe at any cadence (the engine only acts when something is due; same-ms repeats are harmless). A
 * cadence of 100 ms or faster keeps announce and state rates exact; a slower or late tick sends at most ONE frame
 * per due item and re-anchors the schedule (no catch-up burst). A pending radio status defers same-destination
 * traffic to the next tick; a 10 ms cadence keeps ANNOUNCE/STATE collisions below one state period. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sw_air.h"
#include "sw_mesh_cfg.h"
#include "sw_peers.h"
#include "sw_ranging.h"
#include "sw_timebase.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Send one frame. dst == NULL means broadcast. true = handed to the radio. The final result (a unicast's MAC ACK, a
     * broadcast's transmission) arrives later through sw_mesh_on_send_status(), once per frame, in send order. */
    bool     (*radio_send)(void *ctx, const uint8_t *dst, const uint8_t *buf, size_t len);
    uint32_t (*now_ms)(void *ctx);                         /* monotonic ms, wraps at 2^32 */
    void     (*own_mac)(void *ctx, uint8_t out[SW_MAC_LEN]);   /* read once, at init */
} sw_mesh_hal_t;

typedef enum {
    SW_SENT_NONE = 0,    /* ok */
    SW_SENT_TX_FAIL      /* no MAC ACK / not transmitted, or no radio status within SW_CFG_SENT_TIMEOUT_MS */
} sw_sent_reason_t;

/* Every callback is optional (NULL = ignore). Pointers are valid only during the call. */
typedef struct {
    void (*on_peer_join)(void *ctx, const sw_peer_t *p);        /* first frame from a new MAC, or a LOST peer heard again */
    void (*on_peer_leave)(void *ctx, const sw_peer_t *p);       /* silent for more than peer_timeout_ms: now LOST (it stays
                                                                   in the table); final stats */
    void (*on_peer_id)(void *ctx, const sw_peer_t *p, const char *old_id);   /* id changed (also "" -> first id) */
    void (*on_msg)(void *ctx, const uint8_t src[SW_MAC_LEN], bool unicast, uint16_t seq,
                   const uint8_t *payload, size_t len, int8_t rssi);
    /* A peer's STATE (contract 8.2 peer_state). Rate-gated PER PEER to our own state_hz: at most one call per
     * 1/state_hz, the newest state wins (a state that arrives inside the gate replaces the held one; the held one is
     * delivered at the first tick after the gate opens). age_ms: how old the state is NOW (its age when the peer put
     * it on air, plus the time it was held here). rssi: of the frame that carried it. */
    void (*on_state)(void *ctx, const uint8_t src[SW_MAC_LEN], uint16_t age_ms,
                     const uint8_t *blob, size_t len, int8_t rssi);
    /* A frame from another MAC that carries the id of an ACTIVE peer, or our own id: the frame is ignored (no join, no
     * delivery). Reported once per (MAC, id): not again until that MAC is heard with another id (or becomes a peer), or
     * our own id changes. rx_dup_id still counts every ignored frame. A MAC that carries the id of a LOST peer is a board
     * swap, not a duplicate: it takes the entry over. */
    void (*on_dup_id)(void *ctx, const uint8_t src[SW_MAC_LEN], const char *id);
    /* One frame per destination may be in flight, so a dropped callback cannot acknowledge a later message as this
     * one. A blocked destination returns SW_MESH_E_QUEUE_FULL until that frame's callback (even after timeout), or until
     * SW_CFG_STATUS_LOST_MS if the callback never comes (then the frame is given up: counters.tx_status_lost).
     * The result of a message sent through the API (sw_mesh_send / sw_mesh_broadcast that returned SW_MESH_OK), once per
     * message, contract 8.1 `sent`: ok + unicast = the MAC-level ACK, ok + broadcast = transmitted. A failed status
     * and no status within SW_CFG_SENT_TIMEOUT_MS are both reason SW_SENT_TX_FAIL. Never called for the engine's
     * own frames (announce, state), and not for calls that fail at once (those return an error code). seq: the value
     * sw_mesh_send / sw_mesh_broadcast gave back. */
    void (*on_sent)(void *ctx, uint16_t seq, bool unicast, bool ok, sw_sent_reason_t reason);
} sw_mesh_sink_t;

typedef struct {
    /* tx */
    uint32_t tx_announce, tx_state, tx_msg_uni, tx_msg_bcast;
    uint32_t tx_radio_fail;          /* radio_send returned false */
    uint32_t tx_blocked_no_id;       /* a frame was due or requested but our id is empty (tx_requires_id) */
    uint32_t state_stale_skips;      /* state slots skipped because the last set_state was older than state_max_age_ms */
    uint32_t rx_state_held;          /* peer STATEs that arrived inside the rate gate and were held */
    uint32_t rx_state_replaced;      /* held STATEs replaced by a newer one, never delivered (the gate's "older ones are dropped") */
    uint32_t tx_status_uni_ok, tx_status_uni_fail, tx_status_bcast_ok, tx_status_bcast_fail, tx_status_unknown;
    uint32_t tx_status_nomatch;      /* a radio status with no frame waiting for it (late after a timeout or after the reclaim, or never sent): attributed to nothing */
    uint32_t tx_status_timeout;      /* frames whose radio status did not arrive within SW_CFG_SENT_TIMEOUT_MS */
    uint32_t tx_status_lost;         /* markers removed because no status came within SW_CFG_STATUS_LOST_MS (the destination was blocked until then) */
    uint32_t tx_pend_full;           /* a frame (ours or the API's) refused because SW_CFG_PENDING_MAX statuses are awaited */
    /* rx */
    uint32_t rx_ok;                  /* valid frames processed (not counting full-table drops) */
    uint32_t rx_own;                 /* frames from our own MAC, ignored */
    uint32_t rx_bad_len;             /* shorter than the header or longer than 250 bytes */
    uint32_t rx_bad_swarm, rx_bad_version, rx_bad_type, rx_bad_id, rx_bad_payload;
    uint32_t rx_peers_full;          /* valid frames from a new MAC dropped: the table is full */
    uint32_t rx_seq_dup, rx_seq_old; /* stream frames dropped as duplicates / late */
    uint32_t rx_dup_id;              /* frames ignored because their id is taken by another active peer (or is ours) */
    /* peers */
    uint32_t peer_joins, peer_leaves, peer_id_changes;
} sw_mesh_counters_t;

typedef enum {
    SW_MESH_OK = 0,
    SW_MESH_E_ARG,
    SW_MESH_E_NO_PEER,   /* unicast to a MAC that is not an ACTIVE peer (unknown, or lost) */
    SW_MESH_E_TOO_BIG,
    SW_MESH_E_NO_ID,     /* tx_requires_id and our id is empty (contract 8.3: the Pi sees bad_arg, field "id") */
    SW_MESH_E_RADIO,     /* radio_send returned false (contract reason tx_fail) */
    SW_MESH_E_QUEUE_FULL /* pending slots full, or dst has an outstanding status (contract reason queue_full) */
} sw_mesh_err_t;

typedef struct {
    bool    used;
    uint8_t mac[SW_MAC_LEN];
    char    id[SW_ID_MAX + 1];
} sw_dup_t;

/* the newest STATE of one peer, waiting for the rate gate to open (indexed like the peer table) */
typedef struct {
    bool     pending;
    uint16_t len;
    uint16_t age_ms;                 /* age when it was put on air */
    int8_t   rssi;
    uint32_t rx_ms;                  /* local time it arrived */
    uint8_t  data[SW_AIR_STATE_MAX];
} sw_state_hold_t;

/* a frame handed to the radio, waiting for its send status (a FIFO: ESP-NOW reports in send order) */
typedef struct {
    uint8_t  dst[SW_MAC_LEN];        /* ff:ff:ff:ff:ff:ff for a broadcast */
    uint32_t sent_ms;
    uint16_t seq;
    bool     api;                    /* sent through sw_mesh_send / sw_mesh_broadcast: the sink wants the result */
    bool     unicast;
    bool     expired;                /* failed/ambiguous: retained until its callback or SW_CFG_STATUS_LOST_MS; blocks new sends to dst */
} sw_pend_t;

typedef struct {
    const sw_mesh_hal_t  *hal;
    void                 *hctx;
    const sw_mesh_sink_t *sink;
    void                 *sctx;
    sw_mesh_cfg_t         cfg;
    uint8_t               own[SW_MAC_LEN];
    char                  id[SW_ID_MAX + 1];
    sw_peers_t            peers;
    sw_dup_t              dup[SW_CFG_DUP_TRACK];   /* reported duplicate (MAC, id) pairs */
    uint8_t               dup_next;
    sw_state_hold_t       hold[SW_PEERS_MAX];
    sw_pend_t             pend[SW_CFG_PENDING_MAX];
    uint8_t               pend_n;
    sw_timebase_t         tb;
    sw_ranging_t          ranging;
    uint16_t              bseq;          /* broadcast-stream sequence (announce, state, broadcast msg) */
    uint16_t              useq;          /* unicast message counter */
    uint32_t              next_announce_ms, next_state_ms;
    bool                  state_valid;
    uint16_t              state_len;
    uint32_t              state_set_ms;
    uint8_t               state[SW_AIR_STATE_MAX];
    uint8_t               txbuf[SW_AIR_FRAME_MAX];
    sw_mesh_counters_t    cnt;
} sw_mesh_t;

/* Start the engine: validates cfg (false = rejected, engine unusable), reads the own MAC, empty id, no state.
 * The first tick announces. Re-init = a node reset: all seq/peers/time-base state starts again. */
bool sw_mesh_init(sw_mesh_t *m, const sw_mesh_cfg_t *cfg, const sw_mesh_hal_t *hal, void *hctx,
                  const sw_mesh_sink_t *sink, void *sctx);
/* Change the tunables on a running engine (peers, offset, seq state stay). false = rejected, nothing changed. */
bool sw_mesh_set_config(sw_mesh_t *m, const sw_mesh_cfg_t *cfg);
const sw_mesh_cfg_t *sw_mesh_config(const sw_mesh_t *m);

/* From the radio's receive callback. rssi in dBm. Never trusts len or content. */
void sw_mesh_on_radio_rx(sw_mesh_t *m, const uint8_t src[SW_MAC_LEN], int8_t rssi, const uint8_t *buf, size_t len);
/* From the radio's send-status callback: the MAC-level result of a frame sent to dst (broadcast MAC: transmission result). */
void sw_mesh_on_send_status(sw_mesh_t *m, const uint8_t dst[SW_MAC_LEN], bool ok);
void sw_mesh_tick(sw_mesh_t *m);

/* "" or [A-Z0-9_]{1,16}. The next announce carries it. false if invalid (id unchanged). */
bool sw_mesh_set_id(sw_mesh_t *m, const char *id);
const char *sw_mesh_get_id(const sw_mesh_t *m);
/* The Pi's latest state. 0..SW_AIR_STATE_MAX bytes; len 0 clears it (nothing is broadcast). Each call restarts the
 * state age. SW_MESH_E_ARG (NULL blob), SW_MESH_E_TOO_BIG, SW_MESH_E_NO_ID (tx_requires_id and our id is empty: nothing
 * is stored); the contract limit of 180 bytes (SW_AIR_DATA_MAX) is the UART layer's to enforce. */
sw_mesh_err_t sw_mesh_set_state(sw_mesh_t *m, const uint8_t *blob, size_t len);
bool sw_mesh_state_fresh(const sw_mesh_t *m);          /* a state exists and is not older than state_max_age_ms */

/* Unicast to an ACTIVE peer. seq_out (may be NULL) gets the unicast counter value the frame carries, only on
 * SW_MESH_OK; then exactly one on_sent follows (the MAC ACK result), within SW_CFG_SENT_QUEUE_BOUND_MS of the command (SW_CFG_SENT_TIMEOUT_MS + two tick periods; the rest of SW_CFG_SENT_BOUND_MS is the UART link, see sw_mesh_cfg.h). Any other
 * return value is final: nothing was sent, no seq was used, no on_sent. */
sw_mesh_err_t sw_mesh_send(sw_mesh_t *m, const uint8_t dst[SW_MAC_LEN], const uint8_t *payload, size_t len, uint16_t *seq_out);
/* Broadcast message (part of the broadcast stream). Same result rules as sw_mesh_send (on_sent: transmitted or not). */
sw_mesh_err_t sw_mesh_broadcast(sw_mesh_t *m, const uint8_t *payload, size_t len, uint16_t *seq_out);

/* Peer table read API. Entries are ACTIVE or LOST (sw_peer_t.state); a lost peer stays listed until a new peer needs the
 * room (the oldest lost entry is reused) or a new MAC takes over its id. Pointers stay valid until the next engine call. */
unsigned sw_mesh_peer_total(const sw_mesh_t *m);                                       /* all entries */
unsigned sw_mesh_peer_active_count(const sw_mesh_t *m);                                /* ACTIVE entries (status.peers) */
const sw_peer_t *sw_mesh_peer_at(const sw_mesh_t *m, unsigned n);                      /* n-th entry of 0..total-1, or NULL */
const sw_peer_t *sw_mesh_peer_find(const sw_mesh_t *m, const uint8_t mac[SW_MAC_LEN]); /* active or lost, or NULL */
const sw_peer_t *sw_mesh_peer_find_id(const sw_mesh_t *m, const char *id);             /* the ACTIVE peer with this id, or NULL */
uint32_t sw_mesh_peer_age_ms(const sw_mesh_t *m, const sw_peer_t *p);                  /* ms since the last frame (peers: last_seen_ms) */

const sw_mesh_counters_t *sw_mesh_counters(const sw_mesh_t *m);
void sw_mesh_counters_clear(sw_mesh_t *m);

/* the seq the next unicast / broadcast message will carry (for reporting a refused send) */
uint16_t sw_mesh_next_seq(const sw_mesh_t *m, bool unicast);

/* the engine's local clock (the HAL's now_ms): lets the UART layer report uptime on the same time base */
uint32_t sw_mesh_now_ms(const sw_mesh_t *m);

/* time base */
uint32_t sw_mesh_time_now(const sw_mesh_t *m);
int32_t sw_mesh_time_offset_ms(const sw_mesh_t *m);  /* mesh time minus local time, signed modular ms */
bool sw_mesh_time_synced(const sw_mesh_t *m);
const uint8_t *sw_mesh_time_reference(const sw_mesh_t *m);
const sw_ranging_t *sw_mesh_ranging(const sw_mesh_t *m);

#ifdef __cplusplus
}
#endif
