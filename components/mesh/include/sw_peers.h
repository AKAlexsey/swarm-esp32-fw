/* Peer table: who is on the air, how well we hear them. Fixed capacity, no allocation, pure C.
 * An entry is ACTIVE (heard within the timeout) or LOST (silent for longer). A lost entry stays in the table, with
 * its last statistics, until a frame from the same MAC revives it, a new MAC with the same id replaces it (a board
 * swap), or a new MAC needs the room (the OLDEST lost entry is reused). An active entry is never evicted.
 * Time values are the caller's local ms clock (wraps at 2^32); every comparison is a signed 32-bit difference,
 * so a wrap is harmless. The table knows nothing about the radio or the sink: sw_mesh turns the results into events.
 *
 * Sequence tracking (the broadcast stream only, u16 with wrap), d = (seq - last) mod 2^16:
 *   d == 0                              duplicate: ignored, counted
 *   1 <= d <= seq_gap_max               accepted, d-1 frames counted as lost
 *   d >= 2^16 - seq_reorder_win         a frame from the recent past (reordered). Its bit in seq_bits set: a
 *                                       duplicate (SW_SEQ_DUP). Otherwise SW_SEQ_OLD: it arrives late, a frame that
 *                                       had been counted lost is un-counted (lost--, rx_stream++), and the engine
 *                                       must not let it overwrite newer data
 *   anything else                       a big jump (a sender reboot restarts its seq, or a very long gap): resync
 *                                       to the new value, no loss counted, resync counted */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sw_air.h"
#include "sw_mesh_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SW_PEERS_MAX 16   /* 5 drones + laptop boards + spares; below the ESP-NOW limit of 20 unencrypted peers */

typedef enum { SW_PEER_ACTIVE = 1, SW_PEER_LOST = 2 } sw_peer_state_t;

typedef struct {
    bool     used;
    sw_peer_state_t state;           /* meaningful while used */
    uint8_t  mac[SW_MAC_LEN];
    char     id[SW_ID_MAX + 1];      /* "" until an ANNOUNCE arrived */
    uint32_t first_seen_ms;
    uint32_t last_seen_ms;
    int8_t   rssi_last;              /* dBm of the last valid frame */
    int8_t   rssi_avg;               /* smoothed, dBm */
    int16_t  rssi_avg_q3;            /* internal: smoothed RSSI * 8 */
    uint32_t rx_frames;              /* all valid frames from this peer */
    uint32_t rx_stream;              /* accepted frames of the broadcast stream (loss = lost / (lost + rx_stream)) */
    uint32_t lost;                   /* frames missing from the broadcast stream, from seq gaps */
    uint32_t seq_dups;               /* duplicate seq */
    uint32_t seq_old;                /* late frames (reordered: seq slightly behind, not seen before) */
    uint32_t seq_resyncs;            /* big jumps: sender reboot or very long gap */
    uint32_t tx_ok;                  /* unicast frames to this peer acknowledged by the radio */
    uint32_t tx_fail;                /* unicast frames to this peer that the radio reported as failed */
    bool     state_has_last;         /* a STATE of this peer has been delivered (the peer_state rate gate) */
    uint32_t state_last_ms;          /* local time of the last delivered STATE */
    bool     has_seq;
    uint16_t last_seq;
    uint32_t seq_bits;               /* bit k set: seq (last_seq - k) was received; bit 0 is last_seq */
} sw_peer_t;

typedef struct {
    sw_peer_t e[SW_PEERS_MAX];
    unsigned  count;                 /* used entries, active or lost */
    unsigned  active;                /* used entries in state ACTIVE */
    uint32_t  full_drops;            /* frames from a new MAC dropped because the table was full of active peers */
} sw_peers_t;

typedef enum { SW_SEQ_NONE = 0, SW_SEQ_ACCEPT, SW_SEQ_DUP, SW_SEQ_OLD } sw_seq_verdict_t;

typedef struct {
    sw_peer_t       *peer;       /* NULL when the table was full */
    bool             joined;     /* the peer became ACTIVE with this frame: a new MAC, or a lost one heard again */
    bool             revived;    /* joined, and the entry already existed as LOST (its statistics start again) */
    sw_seq_verdict_t seq;        /* SW_SEQ_NONE: frame is not part of the stream */
} sw_peers_rx_t;

void sw_peers_init(sw_peers_t *t);
/* Account one valid frame from `mac`. A new MAC gets a free entry, else the oldest LOST one; with neither the table is
 * full of active peers (returns false, full_drops++, nothing is touched). A frame from a LOST MAC makes it ACTIVE again
 * with fresh statistics (joined + revived). */
bool sw_peers_rx(sw_peers_t *t, const sw_mesh_cfg_t *cfg, const uint8_t *mac, int8_t rssi, uint32_t now_ms,
                 bool in_stream, uint16_t seq, sw_peers_rx_t *out);
/* Store the peer's id; returns true if it differs from the stored one (old id copied to old_id, may be NULL). */
bool sw_peers_set_id(sw_peer_t *p, const char *id, char *old_id);
sw_peer_t *sw_peers_find(sw_peers_t *t, const uint8_t *mac);
const sw_peer_t *sw_peers_lookup(const sw_peers_t *t, const uint8_t *mac);   /* read-only variant */
/* an entry with this non-empty id and a MAC other than `except` (may be NULL), or NULL. active_only: skip LOST entries */
const sw_peer_t *sw_peers_find_id(const sw_peers_t *t, const char *id, const uint8_t *except, bool active_only);
/* free every LOST entry with this id and a MAC other than `except` (a board swap: the new board replaces them);
 * returns how many */
unsigned sw_peers_drop_lost_id(sw_peers_t *t, const char *id, const uint8_t *except);
/* n-th entry (active or lost) in table order, or NULL */
const sw_peer_t *sw_peers_nth(const sw_peers_t *t, unsigned n);
/* lowest MAC among ACTIVE peers, or NULL when there is none */
const uint8_t *sw_peers_lowest_mac(const sw_peers_t *t);
/* An ACTIVE peer silent for MORE than timeout_ms becomes LOST: the entry is marked first, then on_leave (may be NULL)
 * is called with it (final statistics). It stays in the table. Returns the number of peers that were lost. */
unsigned sw_peers_expire(sw_peers_t *t, uint32_t now_ms, uint32_t timeout_ms,
                         void (*on_leave)(void *ctx, const sw_peer_t *p), void *ctx);
/* feed the radio's send-status callback; false if the MAC is not in the table */
bool sw_peers_tx_status(sw_peers_t *t, const uint8_t *mac, bool ok);

#ifdef __cplusplus
}
#endif
