/* Peer table: who is on the air, how well we hear them. Fixed capacity, no allocation, pure C.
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

typedef struct {
    bool     used;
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
    bool     dup_reported;           /* the engine already told the sink that this peer's id is a duplicate */
    bool     has_seq;
    uint16_t last_seq;
    uint32_t seq_bits;               /* bit k set: seq (last_seq - k) was received; bit 0 is last_seq */
} sw_peer_t;

typedef struct {
    sw_peer_t e[SW_PEERS_MAX];
    unsigned  count;
    uint32_t  full_drops;            /* frames from a new MAC dropped because the table was full */
} sw_peers_t;

typedef enum { SW_SEQ_NONE = 0, SW_SEQ_ACCEPT, SW_SEQ_DUP, SW_SEQ_OLD } sw_seq_verdict_t;

typedef struct {
    sw_peer_t       *peer;       /* NULL when the table was full */
    bool             is_new;     /* first frame from this MAC */
    sw_seq_verdict_t seq;        /* SW_SEQ_NONE: frame is not part of the stream */
} sw_peers_rx_t;

void sw_peers_init(sw_peers_t *t);
/* Account one valid frame from `mac`. Creates the entry for a new MAC (is_new) unless the table is full
 * (returns false, full_drops++, nothing is touched: a live peer is never evicted). */
bool sw_peers_rx(sw_peers_t *t, const sw_mesh_cfg_t *cfg, const uint8_t *mac, int8_t rssi, uint32_t now_ms,
                 bool in_stream, uint16_t seq, sw_peers_rx_t *out);
/* Store the peer's id; returns true if it differs from the stored one (old id copied to old_id, may be NULL).
 * A changed id also clears dup_reported: the new id is judged afresh. */
bool sw_peers_set_id(sw_peer_t *p, const char *id, char *old_id);
sw_peer_t *sw_peers_find(sw_peers_t *t, const uint8_t *mac);
const sw_peer_t *sw_peers_lookup(const sw_peers_t *t, const uint8_t *mac);   /* read-only variant */
/* an entry with this non-empty id and a MAC other than `except` (may be NULL), or NULL */
const sw_peer_t *sw_peers_find_id(const sw_peers_t *t, const char *id, const uint8_t *except);
/* n-th live entry in table order, or NULL */
const sw_peer_t *sw_peers_nth(const sw_peers_t *t, unsigned n);
/* lowest MAC among live peers, or NULL when empty */
const uint8_t *sw_peers_lowest_mac(const sw_peers_t *t);
/* A peer silent for MORE than timeout_ms leaves: on_leave (may be NULL) is called with the entry, then it is freed.
 * Returns the number of peers removed. */
unsigned sw_peers_expire(sw_peers_t *t, uint32_t now_ms, uint32_t timeout_ms,
                         void (*on_leave)(void *ctx, const sw_peer_t *p), void *ctx);
/* forget which peers were already reported as duplicates (our own id changed, so every verdict is new) */
void sw_peers_clear_dup_reported(sw_peers_t *t);
/* feed the radio's send-status callback; false if the MAC is not in the table */
bool sw_peers_tx_status(sw_peers_t *t, const uint8_t *mac, bool ok);

#ifdef __cplusplus
}
#endif
