/* ESP-IDF glue for the mesh engine (components/mesh): runs sw_mesh_t on the ESP-NOW radio.
 *
 * Threading (the rules the whole component is built on):
 *  - The ESP-NOW receive and send-status callbacks run in the Wi-Fi task. They ONLY copy into a static
 *    FreeRTOS queue, wake the mesh task and return. Received frames and send statuses use TWO queues: a full receive queue
 *    drops the frame and counts it (stats.rx_q_drops), which is a radio loss like any other. A send status must NEVER
 *    be lost: the engine allows one frame per destination and waits for its status, so a lost status silences that
 *    destination (for the broadcast one: the whole node) until the engine's SW_CFG_STATUS_LOST_MS reclaim. The status queue
 *    is therefore its own, never shared with received frames, and at least as deep as the number of frames the engine can
 *    have outstanding (MESH_ESP_TXS_Q_DEPTH, static-asserted below); stats.txs_q_drops must stay 0.
 *  - ONE mesh task owns the sw_mesh_t. It sleeps on a task notification (given by both callbacks) for at most MESH_ESP_LOOP_MS, drains
 *    the status queue and then the receive queue, feeds on_send_status / on_radio_rx, runs tick() at least every
 *    MESH_ESP_LOOP_MS, and executes commands. Nothing else touches the engine.
 *  - Other tasks (the link task: set_id, later UART v2) call mesh_esp_set_id / _set_state / _send /
 *    _broadcast / _set_radio. These put a command into a second static queue and return at once (true = queued,
 *    false = not running, bad argument or queue full). set_id is the exception (a mailbox, see mesh_esp_set_id).
 *    The engine's verdict (no such peer, no id, ...) is only counted (stats.cmd_failed), not returned.
 *  - Counters and the radio read-back are copied out under a spinlock (mesh_esp_snapshot, mesh_esp_radio_info).
 *
 * Nothing here ever connects to an access point, and nothing here prints: the release build adds no UART0 output. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "sw_mesh.h"

#ifdef __cplusplus
extern "C" {
#endif

/* env:esp32dev_meshtest defines SW_MESHTEST=1 (platformio.ini). Every release build has it 0. */
#ifndef SW_MESHTEST
#define SW_MESHTEST 0
#endif

/* ---- radio defaults (the mesh tunables themselves come from sw_mesh_cfg_t) ---- */
#define MESH_ESP_COUNTRY_DEF   "DE"   /* ETSI: channels 1..13 allowed (the "01" world default only allows 1..11) */

/* ---- sizing (README "ESP32 glue" explains the numbers) ---- */
#define MESH_ESP_RX_Q_DEPTH    16     /* received frames from the Wi-Fi task (a full queue = a radio loss, counted) */
/* Send statuses from the Wi-Fi task. The engine hands at most SW_CFG_PENDING_MAX frames to the radio before their statuses are back
 * (it refuses the rest), so SW_CFG_PENDING_MAX slots cannot overflow. Twice that: after a marker was reclaimed (a status that is
 * merely very late, SW_CFG_STATUS_LOST_MS) the destination may get a new frame while the old status is still on its way. */
#define MESH_ESP_TXS_Q_DEPTH   (2 * SW_CFG_PENDING_MAX)
_Static_assert(MESH_ESP_TXS_Q_DEPTH >= SW_CFG_PENDING_MAX, "the send-status queue must hold every status the engine can be waiting for");
#define MESH_ESP_CMD_Q_DEPTH   8      /* commands from other tasks */
#define MESH_ESP_LOOP_MS       SW_CFG_TICK_MS   /* mesh task wake-up bound: tick() runs at least this often; the `sent` deadline derives from it (sw_mesh_cfg.h) */
#define MESH_ESP_TASK_PRIO     4      /* below the link task (5): the Pi link is never delayed by the mesh */
#ifndef MESH_ESP_TASK_STACK
#if SW_MESHTEST
#define MESH_ESP_TASK_STACK    6144   /* the test sink formats JSON in this task */
#else
#define MESH_ESP_TASK_STACK    5120   /* F2: the UART adapter runs in this task (second JSON validation, line formatting): +1 KB */
#endif
#endif

/* Called inside the mesh task, so they may read the engine but MUST NOT block and must not call the mesh_esp_* API
 * that queues (use the engine API directly in on_cycle). Both are optional. */
typedef struct {
    const sw_mesh_sink_t *sink;                 /* engine events, called after the glue's own bookkeeping */
    void                 *sink_ctx;
    void (*on_cycle)(void *ctx, sw_mesh_t *m);  /* once per mesh-task loop (<= MESH_ESP_LOOP_MS), after tick() */
    void                 *cycle_ctx;
    /* UART v2 (src/mesh_link.c) takes over two steps of the mesh task. Both are optional, both run in the mesh task, and
     * neither may block. */
    void (*rx)(void *ctx, const uint8_t src[SW_MAC_LEN], int8_t rssi, const uint8_t *buf, size_t len);   /* NULL: sw_mesh_on_radio_rx */
    void (*tick)(void *ctx, sw_mesh_t *m);      /* NULL: sw_mesh_tick. Also where the UART commands are executed */
    void                 *drv_ctx;              /* the ctx of rx and tick */
} mesh_esp_hooks_t;

typedef struct {
    sw_mesh_cfg_t    mesh;                      /* channel and tx_power_dbm are applied to the radio here */
    char             country[3];                /* Wi-Fi country code; must allow mesh.channel */
    mesh_esp_hooks_t hooks;
} mesh_esp_config_t;

/* Glue counters. All only ever increase; each field is written by one context (Wi-Fi task, mesh task, or a caller). */
typedef struct {
    uint32_t rx_cb, rx_q_drops;                 /* ESP-NOW frames received / dropped because the queue was full */
    uint32_t txs_cb, txs_q_drops;               /* send-status callbacks / dropped: txs_q_drops must stay 0 (own queue, see above) */
    uint32_t cmd_q_drops, cmd_failed;           /* commands refused (queue full) / refused by the engine */
    uint32_t radio_send_ok, radio_send_fail;    /* esp_now_send results */
    uint32_t peer_add, peer_add_lazy, peer_add_fail, peer_full, peer_del;  /* ESP-NOW peer list bookkeeping */
    uint32_t ev_join, ev_leave, ev_id, ev_msg, ev_state, ev_dup;            /* default event sink: counted, dropped */
    uint32_t loops, loop_gap_ms_max;            /* mesh task iterations; longest gap between two ticks */
    uint32_t start_ms;                          /* esp_timer ms at which the engine started (end of radio bring-up) */
    int32_t  last_send_err;                     /* last failing esp_now_send / esp_now_add_peer code */
    /* read at call time, not counters */
    uint32_t heap_free, heap_min, task_stack_hwm;
} mesh_esp_stats_t;

typedef struct {
    bool     up;                                /* bring-up finished */
    uint8_t  channel;                           /* esp_wifi_get_channel */
    int8_t   tx_power;                          /* esp_wifi_get_max_tx_power, 0.25 dBm units (quantised by the driver) */
    char     country[3];                        /* esp_wifi_get_country */
    uint8_t  schan, nchan;                      /* allowed channels: schan .. schan + nchan - 1 */
} mesh_esp_radio_t;

typedef struct {
    sw_mesh_counters_t cnt;                     /* engine counters, refreshed by the mesh task every loop */
    uint8_t            peers;
    bool               time_synced;
} mesh_esp_snapshot_t;

void mesh_esp_config_default(mesh_esp_config_t *c);

/* Bring the radio up and start the mesh task. Call once, after identity_init() (it initialises NVS, which Wi-Fi needs).
 * `id` is the drone id from NVS ("" or NULL = none yet). On any error the firmware keeps running without a mesh
 * (every API below then returns false) and nothing is left half-started. */
esp_err_t mesh_esp_start(const mesh_esp_config_t *c, const char *id);
bool      mesh_esp_running(void);
/* true once mesh_esp_start() has returned, success or not (it is the "the bring-up result is known" flag): from then on
 * mesh_esp_running() is final until a reboot. The link task waits for it, bounded, before it writes `hello` (caps). */
bool      mesh_esp_start_done(void);
/* The engine instance: valid (but not initialised) before mesh_esp_start, so a layer above can hold the pointer. Only the mesh
 * task may call engine functions on it once the mesh runs. */
sw_mesh_t *mesh_esp_engine(void);
/* MESH TASK ONLY (from the hooks): apply channel and TX power to the radio, all or nothing (the old values are put back if the
 * driver refuses one), and remember them. Used by mesh_config (UART v2). */
bool mesh_esp_radio_apply(const sw_mesh_cfg_t *c);
/* The TX power the driver really uses, in whole dBm (the driver quantises: 8 dBm is read back as 7). Any task. */
int  mesh_esp_tx_power_dbm(void);

/* Command API, safe from any task. */
/* The id the engine must use: "" or [A-Z0-9_]{1,16}. Not a queued command: it is recorded in a one-slot mailbox (sw_idslot) that the mesh
 * task empties on every loop, so it is never lost, whether the radio is still coming up, the command queue is full or the mesh never
 * starts. The newest id wins. Returns false only for an invalid id. The id start() was given is replaced by it on the first loop. */
bool mesh_esp_set_id(const char *id);
bool mesh_esp_set_state(const uint8_t *blob, size_t len);                 /* 0..SW_AIR_STATE_MAX, 0 clears */
bool mesh_esp_send(const uint8_t dst[SW_MAC_LEN], const uint8_t *payload, size_t len);   /* unicast, 0..243 */
bool mesh_esp_broadcast(const uint8_t *payload, size_t len);
/* channel 0 / tx_power_dbm 0 = leave unchanged. Validated like sw_mesh_cfg_t (channel 1..13, tx power 2..20 dBm). */
bool mesh_esp_set_radio(uint8_t channel, uint8_t tx_power_dbm);

/* Read-only views. */
void mesh_esp_stats(mesh_esp_stats_t *out);
void mesh_esp_snapshot(mesh_esp_snapshot_t *out);
void mesh_esp_radio_info(mesh_esp_radio_t *out);

#ifdef __cplusplus
}
#endif
