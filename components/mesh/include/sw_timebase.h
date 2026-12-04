/* Mesh time base, reserved for scheduled ranging (nothing schedules with it yet). Pure C.
 *
 * mesh time = local ms + offset (u32, wraps; compare with signed differences).
 * Reference = the node with the LOWEST MAC among ourselves and the live peers. Every other node takes its offset
 * from the reference's ANNOUNCE mesh time. Accuracy is the ESP-NOW receive-callback jitter (about a millisecond or
 * a few); hardware-timestamped ranging will need more, that is a later task.
 *
 * Rules:
 *  - An ANNOUNCE only counts if it carries SW_AIR_F_TIME_VALID (the sender is itself synchronised).
 *  - A node without an offset adopts the time of the first valid ANNOUNCE it hears, from anyone: a new node, even one
 *    with the lowest MAC, joins the running swarm time instead of resetting it.
 *  - Nobody valid heard and we are the lowest MAC for timebase_hold_ms since init: we become the origin (offset 0).
 *    That is how a cold-started swarm picks its time, and there is no startup jump.
 *  - Synchronised nodes follow only the reference: an error above timebase_jump_ms is adopted at once, a smaller one
 *    is smoothed (offset += error / 2^timebase_smooth_shift, rounded away from zero so it converges to 0).
 *  - When the reference leaves, the next lowest MAC becomes reference and KEEPS its offset: mesh time continues
 *    without a jump on that node; the others follow its next ANNOUNCE (within one announce period).
 *  - When the reference changes (it left, or a lower MAC appeared) the confirmation timer restarts, so a node that was
 *    synchronised stays synchronised for one more peer_timeout_ms while the new reference makes itself heard.
 *  - is_synced: we are the reference with an offset, or the last update from the reference is not older than
 *    peer_timeout_ms. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "sw_air.h"
#include "sw_mesh_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t  own[SW_MAC_LEN];
    uint8_t  cand[SW_MAC_LEN];       /* lowest live peer MAC */
    bool     has_cand;
    int32_t  offset;
    bool     have_offset;
    uint32_t last_sync_ms;           /* local time of the last offset update */
    uint32_t init_ms;
    uint32_t hold_ms, jump_ms, sync_timeout_ms;
    uint8_t  smooth_shift;
    uint32_t jumps;                  /* offset adopted at once */
    uint32_t updates;                /* smoothed updates */
} sw_timebase_t;

void sw_timebase_init(sw_timebase_t *tb, const sw_mesh_cfg_t *cfg, const uint8_t own_mac[SW_MAC_LEN], uint32_t local_ms);
/* Apply new tunables (keeps the offset). */
void sw_timebase_configure(sw_timebase_t *tb, const sw_mesh_cfg_t *cfg);
/* Tell the time base the lowest MAC among the live peers (NULL: none). Call whenever the peer table changes. */
void sw_timebase_set_lowest_peer(sw_timebase_t *tb, const uint8_t *mac_or_null, uint32_t local_ms);
/* Call regularly (the engine's tick does): handles the start-up hold. */
void sw_timebase_tick(sw_timebase_t *tb, uint32_t local_ms);
/* An ANNOUNCE arrived: remote_mesh_time is the sender's mesh time when it sent it. */
void sw_timebase_on_announce(sw_timebase_t *tb, const uint8_t src[SW_MAC_LEN], uint32_t remote_mesh_time,
                             bool time_valid, uint32_t local_ms);

uint32_t sw_timebase_now(const sw_timebase_t *tb, uint32_t local_ms);
bool sw_timebase_is_synced(const sw_timebase_t *tb, uint32_t local_ms);
/* MAC of the reference: our own MAC while we are it. Always valid, never NULL. */
const uint8_t *sw_timebase_reference_mac(const sw_timebase_t *tb);
bool sw_timebase_is_reference(const sw_timebase_t *tb);

#ifdef __cplusplus
}
#endif
