/* Every mesh tunable in one struct, with defaults and a validator, so the UART layer can set them at runtime.
 * Pure C. The defaults are justified in README ("Mesh behaviour and defaults"); the hardware task tunes them. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Defaults and valid ranges: the ONLY place these numbers are written down. The contract fields (channel, tx power,
 * state_hz, state_max_age_ms, peer_timeout_ms, announce_ms) use the defaults and ranges of contract section 8.1 and
 * 8.3; README "Mesh behaviour and defaults" justifies them. sw_mesh_cfg_default() and sw_mesh_cfg_validate() use
 * nothing else. */
#define SW_CFG_CHANNEL_MIN          1
#define SW_CFG_CHANNEL_MAX          13
#define SW_CFG_CHANNEL_DEF          1          /* band edge, away from the ELRS hop set */
#define SW_CFG_TXPOWER_MIN          2          /* dBm. The ESP-IDF glue converts to 0.25 dBm units (x4) */
#define SW_CFG_TXPOWER_MAX          20
#define SW_CFG_TXPOWER_DEF          8
#define SW_CFG_SWARM_ID_DEF         0x5357u    /* "SW" */
#define SW_CFG_ANNOUNCE_MS_MIN      200
#define SW_CFG_ANNOUNCE_MS_MAX      5000
#define SW_CFG_ANNOUNCE_MS_DEF      1000
#define SW_CFG_TIMEOUT_MIN_FACTOR   2          /* peer_timeout_ms >= factor * announce_ms (own error, SW_CFG_E_TIMEOUT_VS_ANNOUNCE) */
#define SW_CFG_TIMEOUT_MS_MIN       1000
#define SW_CFG_TIMEOUT_MS_MAX       10000
#define SW_CFG_TIMEOUT_MS_DEF       3000
#define SW_CFG_STATE_HZ_MIN         1
#define SW_CFG_STATE_HZ_MAX         10
#define SW_CFG_STATE_HZ_DEF         5
#define SW_CFG_STATE_AGE_MS_MIN     100
#define SW_CFG_STATE_AGE_MS_MAX     5000
#define SW_CFG_STATE_AGE_MS_DEF     500
#define SW_CFG_TX_REQUIRES_ID_DEF   true       /* contract 8.3: nothing is sent while our id is empty */
/* internal tunables (not on the UART): own ranges */
#define SW_CFG_RSSI_SHIFT_MAX       6
#define SW_CFG_RSSI_SHIFT_DEF       2          /* alpha 1/4 */
#define SW_CFG_SEQ_GAP_MIN          1
#define SW_CFG_SEQ_GAP_MAX          0x7FFF
#define SW_CFG_SEQ_GAP_DEF          64
#define SW_CFG_SEQ_WIN_MAX          31         /* the duplicate bitmap is 32 bits wide */
#define SW_CFG_SEQ_WIN_DEF          8
#define SW_CFG_TB_HOLD_MS_MAX       60000
#define SW_CFG_TB_HOLD_MS_DEF       1000
#define SW_CFG_TB_JUMP_MS_MIN       1
#define SW_CFG_TB_JUMP_MS_MAX       60000
#define SW_CFG_TB_JUMP_MS_DEF       100
#define SW_CFG_TB_SHIFT_MAX         6
#define SW_CFG_TB_SHIFT_DEF         2
/* send results (sw_mesh_sink_t.on_sent) */
#define SW_CFG_PENDING_MAX          24         /* frames handed to the radio whose send status is still awaited */
#define SW_CFG_SENT_TIMEOUT_MS      100        /* contract 8.1: no radio status after this long -> reported as tx_fail */
#define SW_CFG_PENDING_GRACE_MS     400        /* a timed-out entry is kept this much longer, so a late status is not
                                                  mistaken for the next frame's */
#define SW_CFG_DUP_TRACK            8          /* (MAC, id) duplicate reports remembered, oldest forgotten first */

typedef struct {
    /* radio (stored and validated here; applied to the radio by the ESP-IDF glue, not by this library) */
    uint8_t  channel;               /* 1..13. Default 1 (band edge, away from the ELRS hop set) */
    uint8_t  tx_power_dbm;          /* 2..20 dBm. Default 8. The glue converts to esp_wifi_set_max_tx_power units (x4) */
    /* protocol */
    uint16_t swarm_id;              /* frames with another id are dropped. Default 0x5357 ("SW") */
    uint32_t announce_ms;           /* 200..5000. Default 1000 */
    uint32_t peer_timeout_ms;       /* 1000..10000 and >= 2*announce_ms. Silent for MORE than this -> lost. Default 3000 */
    uint8_t  state_hz;              /* 1..10. State broadcast rate, and the most peer_state events delivered per peer. Default 5 */
    uint32_t state_max_age_ms;      /* 100..5000. An older state is not re-broadcast. Default 500 */
    bool     tx_requires_id;        /* nothing is sent while our drone id is empty (contract 8.3). Default true */
    /* peer statistics */
    uint8_t  rssi_smooth_shift;     /* 0..6: avg += (rssi - avg) / 2^shift. Default 2 (alpha 1/4) */
    uint16_t seq_gap_max;           /* 1..0x7FFF: a forward seq jump up to this counts as loss, more = resync. Default 64 */
    uint16_t seq_reorder_win;       /* 0..31: a seq this far BEHIND the last one is a late frame (reordered or duplicate). Default 8 */
    /* time base */
    uint32_t timebase_hold_ms;      /* 0..60000: wait this long at boot before becoming the time origin. Default 1000 */
    uint32_t timebase_jump_ms;      /* 1..60000: a larger offset error is adopted at once, a smaller one smoothed. Default 100 */
    uint8_t  timebase_smooth_shift; /* 0..6: offset += error / 2^shift. Default 2 */
} sw_mesh_cfg_t;

typedef enum {
    SW_CFG_OK = 0,
    SW_CFG_E_CHANNEL,
    SW_CFG_E_TX_POWER,
    SW_CFG_E_ANNOUNCE,
    SW_CFG_E_TIMEOUT,              /* peer_timeout_ms outside 1000..10000 */
    SW_CFG_E_TIMEOUT_VS_ANNOUNCE,  /* both in range, but peer_timeout_ms < 2 * announce_ms: peers would flap */
    SW_CFG_E_STATE_HZ,
    SW_CFG_E_STATE_AGE,
    SW_CFG_E_RSSI_SHIFT,
    SW_CFG_E_SEQ_GAP,
    SW_CFG_E_SEQ_WIN,
    SW_CFG_E_TB_HOLD,
    SW_CFG_E_TB_JUMP,
    SW_CFG_E_TB_SHIFT
} sw_mesh_cfg_err_t;

void sw_mesh_cfg_default(sw_mesh_cfg_t *cfg);
sw_mesh_cfg_err_t sw_mesh_cfg_validate(const sw_mesh_cfg_t *cfg);   /* first offending field, or SW_CFG_OK */

#ifdef __cplusplus
}
#endif
