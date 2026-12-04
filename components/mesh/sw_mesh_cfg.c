#include "sw_mesh_cfg.h"

void sw_mesh_cfg_default(sw_mesh_cfg_t *c)
{
    c->channel               = SW_CFG_CHANNEL_DEF;
    c->tx_power_dbm          = SW_CFG_TXPOWER_DEF;
    c->swarm_id              = SW_CFG_SWARM_ID_DEF;
    c->announce_ms           = SW_CFG_ANNOUNCE_MS_DEF;
    c->peer_timeout_ms       = SW_CFG_TIMEOUT_MS_DEF;
    c->state_hz            = SW_CFG_STATE_HZ_DEF;
    c->state_max_age_ms      = SW_CFG_STATE_AGE_MS_DEF;
    c->tx_requires_id        = SW_CFG_TX_REQUIRES_ID_DEF;
    c->rssi_smooth_shift     = SW_CFG_RSSI_SHIFT_DEF;
    c->seq_gap_max           = SW_CFG_SEQ_GAP_DEF;
    c->seq_reorder_win       = SW_CFG_SEQ_WIN_DEF;
    c->timebase_hold_ms      = SW_CFG_TB_HOLD_MS_DEF;
    c->timebase_jump_ms      = SW_CFG_TB_JUMP_MS_DEF;
    c->timebase_smooth_shift = SW_CFG_TB_SHIFT_DEF;
}

sw_mesh_cfg_err_t sw_mesh_cfg_validate(const sw_mesh_cfg_t *c)
{
    if (c->channel < SW_CFG_CHANNEL_MIN || c->channel > SW_CFG_CHANNEL_MAX) {
        return SW_CFG_E_CHANNEL;
    }
    if (c->tx_power_dbm < SW_CFG_TXPOWER_MIN || c->tx_power_dbm > SW_CFG_TXPOWER_MAX) {
        return SW_CFG_E_TX_POWER;
    }
    if (c->announce_ms < SW_CFG_ANNOUNCE_MS_MIN || c->announce_ms > SW_CFG_ANNOUNCE_MS_MAX) {
        return SW_CFG_E_ANNOUNCE;
    }
    if (c->peer_timeout_ms < SW_CFG_TIMEOUT_MS_MIN || c->peer_timeout_ms > SW_CFG_TIMEOUT_MS_MAX) {
        return SW_CFG_E_TIMEOUT;
    }
    if (c->peer_timeout_ms < SW_CFG_TIMEOUT_MIN_FACTOR * c->announce_ms) {
        return SW_CFG_E_TIMEOUT_VS_ANNOUNCE;
    }
    if (c->state_hz < SW_CFG_STATE_HZ_MIN || c->state_hz > SW_CFG_STATE_HZ_MAX) {
        return SW_CFG_E_STATE_HZ;
    }
    if (c->state_max_age_ms < SW_CFG_STATE_AGE_MS_MIN || c->state_max_age_ms > SW_CFG_STATE_AGE_MS_MAX) {
        return SW_CFG_E_STATE_AGE;
    }
    if (c->rssi_smooth_shift > SW_CFG_RSSI_SHIFT_MAX) {
        return SW_CFG_E_RSSI_SHIFT;
    }
    if (c->seq_gap_max < SW_CFG_SEQ_GAP_MIN || c->seq_gap_max > SW_CFG_SEQ_GAP_MAX) {
        return SW_CFG_E_SEQ_GAP;
    }
    if (c->seq_reorder_win > SW_CFG_SEQ_WIN_MAX) {
        return SW_CFG_E_SEQ_WIN;
    }
    if (c->timebase_hold_ms > SW_CFG_TB_HOLD_MS_MAX) {
        return SW_CFG_E_TB_HOLD;
    }
    if (c->timebase_jump_ms < SW_CFG_TB_JUMP_MS_MIN || c->timebase_jump_ms > SW_CFG_TB_JUMP_MS_MAX) {
        return SW_CFG_E_TB_JUMP;
    }
    if (c->timebase_smooth_shift > SW_CFG_TB_SHIFT_MAX) {
        return SW_CFG_E_TB_SHIFT;
    }
    return SW_CFG_OK;
}
