#include "sw_timebase.h"

#include <string.h>

static int32_t tdiff(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b);
}

void sw_timebase_configure(sw_timebase_t *tb, const sw_mesh_cfg_t *cfg)
{
    tb->hold_ms = cfg->timebase_hold_ms;
    tb->jump_ms = cfg->timebase_jump_ms;
    tb->sync_timeout_ms = cfg->peer_timeout_ms;
    tb->smooth_shift = cfg->timebase_smooth_shift;
}

void sw_timebase_init(sw_timebase_t *tb, const sw_mesh_cfg_t *cfg, const uint8_t own_mac[SW_MAC_LEN], uint32_t local_ms)
{
    memset(tb, 0, sizeof *tb);
    memcpy(tb->own, own_mac, SW_MAC_LEN);
    tb->init_ms = local_ms;
    sw_timebase_configure(tb, cfg);
}

bool sw_timebase_is_reference(const sw_timebase_t *tb)
{
    return !tb->has_cand || sw_mac_cmp(tb->own, tb->cand) < 0;
}

const uint8_t *sw_timebase_reference_mac(const sw_timebase_t *tb)
{
    return sw_timebase_is_reference(tb) ? tb->own : tb->cand;
}

void sw_timebase_set_lowest_peer(sw_timebase_t *tb, const uint8_t *mac_or_null, uint32_t local_ms)
{
    const uint8_t *old_ref = sw_timebase_reference_mac(tb);
    uint8_t prev[SW_MAC_LEN];
    memcpy(prev, old_ref, SW_MAC_LEN);
    if (mac_or_null == NULL) {
        tb->has_cand = false;
    } else {
        memcpy(tb->cand, mac_or_null, SW_MAC_LEN);
        tb->has_cand = true;
    }
    if (!sw_mac_equal(prev, sw_timebase_reference_mac(tb))) {
        /* A new reference: the old one's confirmation ran out together with its peer entry. Give the new one a
         * full timeout to make itself heard before we call ourselves unsynchronised. */
        tb->last_sync_ms = local_ms;
    }
}

uint32_t sw_timebase_now(const sw_timebase_t *tb, uint32_t local_ms)
{
    return local_ms + (uint32_t)tb->offset;
}

bool sw_timebase_is_synced(const sw_timebase_t *tb, uint32_t local_ms)
{
    if (!tb->have_offset) {
        return false;
    }
    return sw_timebase_is_reference(tb) || tdiff(local_ms, tb->last_sync_ms) <= (int32_t)tb->sync_timeout_ms;
}

void sw_timebase_tick(sw_timebase_t *tb, uint32_t local_ms)
{
    if (!tb->have_offset && sw_timebase_is_reference(tb) && tdiff(local_ms, tb->init_ms) >= (int32_t)tb->hold_ms) {
        tb->have_offset = true;     /* nobody valid answered: we are the origin */
        tb->offset = 0;
        tb->last_sync_ms = local_ms;
    }
}

void sw_timebase_on_announce(sw_timebase_t *tb, const uint8_t src[SW_MAC_LEN], uint32_t remote_mesh_time,
                             bool time_valid, uint32_t local_ms)
{
    if (!time_valid) {
        return;
    }
    int32_t target = (int32_t)(remote_mesh_time - local_ms);   /* the offset that makes our mesh time equal theirs */
    if (!sw_timebase_is_synced(tb, local_ms)) {
        tb->offset = target;                                   /* first sync, or the reference went quiet */
        tb->have_offset = true;
        tb->last_sync_ms = local_ms;
        tb->jumps++;
        return;
    }
    if (sw_timebase_is_reference(tb) || !sw_mac_equal(src, tb->cand)) {
        return;                                                /* only the reference steers the others */
    }
    /* all offset arithmetic is modulo 2^32: the offsets of two nodes may differ by more than 2^31 */
    int32_t err = (int32_t)((uint32_t)target - (uint32_t)tb->offset);
    uint32_t mag = err < 0 ? 0u - (uint32_t)err : (uint32_t)err;
    if (mag > tb->jump_ms) {
        tb->offset = target;
        tb->jumps++;
    } else {
        int32_t div = (int32_t)(1u << tb->smooth_shift);
        int32_t step = (err + (err < 0 ? -(div - 1) : (div - 1))) / div;   /* away from zero: converges to 0 */
        tb->offset = (int32_t)((uint32_t)tb->offset + (uint32_t)step);
        tb->updates++;
    }
    tb->last_sync_ms = local_ms;
}
