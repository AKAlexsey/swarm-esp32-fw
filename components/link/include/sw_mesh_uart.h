/* UART protocol v2 adapter: connects the mesh engine (components/mesh) to the UART lines of contract section 8.
 * Pure C, no ESP-IDF, no allocation, no UART access: the platform supplies a lock and (on the ESP32) the radio hooks.
 *
 * Who runs what (the rules the ESP32 glue and the tests rely on):
 *   - MESH TASK (owns the engine): sw_mesh_uart_cycle() (commands, engine tick, periodic status) and
 *     sw_mesh_uart_radio_rx(). The engine's sink callbacks (sw_mesh_uart_sink) run inside those two and format a line
 *     each into the queues below.
 *   - LINK TASK (the ONE writer of UART0): sw_mesh_uart_submit() hands a parsed command over, sw_mesh_uart_poll() takes
 *     the next line to write, sw_mesh_uart_pause() applies the OTA barrier.
 *   Queues, command ring, counters and the pause flag are touched under hal.lock/unlock. Everything else is
 *   single-context. With no lock (host tests, hostsim) everything runs in one thread.
 *
 * Lines (all <= 512 bytes, one JSON object, '\n'-terminated):
 *   replies  `sent`, `mesh_config`, `peers` (1..SW_UART_PEERS_LINES numbered parts), `status` reply, and the `error` replies of the mesh
 *            commands. They go first, as v1 replies do, and are never dropped: a command is only executed when the queue has
 *            room for everything it can produce (a send also reserves its `sent`).
 *   events   `rx`, `peer`, the dup_id `error`, the 5 s `status` (never dropped, see below) and `peer_state` (droppable).
 *            While a `send` is on its way (in the command ring, or sent and not yet answered by `sent`) sw_mesh_uart_poll() hands out
 *            replies only: the link task is then idle when `sent` is queued and writes it at once (the `sent` budget, sw_mesh_cfg.h).
 *            The hold ends by itself when `sent` is queued, and never applies once the event queue is 75 % full.
 *            The event queue has SW_UART_EVT_DEPTH slots; once it is 75 % full the OLDEST `peer_state` lines are dropped
 *            and counted in uart_drops, and a new `peer_state` never takes a slot above that mark, so a flood of states
 *            can never push out an `rx`. Reliable lines may use every slot (evicting a queued state if needed).
 *   Beyond the budget (contract 9) the reliable lines are protected on the way in instead: a radio frame is only handed to
 *   the engine when the queue has room for the lines that frame can produce (SW_UART_FRAME_RESERVE); otherwise the frame is
 *   refused like an air loss and counted in uart_drops, and the engine tick waits until its `peer lost` lines fit. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sw_cmd.h"
#include "sw_fmt.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SW_UART_EVT_MAX        320    /* slot size of an event line; the worst case is `rx` 301 bytes (with `to` = a 16-character own id), peer_state 288 (test) */
#define SW_UART_EVT_DEPTH      32
#define SW_UART_EVT_DROP_AT    24     /* 75 % of SW_UART_EVT_DEPTH */
#define SW_UART_REPLY_DEPTH    12
#define SW_UART_CMD_DEPTH      8
#define SW_UART_SENDS_MAX      6      /* API sends whose `sent` is still awaited (an extra send answers queue_full) */
#define SW_UART_PEERS_LINES    4      /* most lines one `peers` reply can need: 16 peers of 107 bytes (test) */
#define SW_UART_FRAME_RESERVE  3      /* reliable lines one radio frame can produce: peer lost (id change), peer joined, rx */
#define SW_UART_STATUS_MS      5000

typedef struct {
    void (*lock)(void *ctx);
    void (*unlock)(void *ctx);
    /* Apply channel and TX power to the radio, in the mesh task (the adapter calls it from sw_mesh_uart_cycle). All or
     * nothing: on failure the radio must be as before. NULL = nothing to apply. */
    bool (*configure)(void *ctx, const sw_mesh_cfg_t *cfg);
    /* The TX power the radio really uses, in whole dBm (the driver quantises: 8 dBm reads back as 7). NULL = the configured one. */
    int (*tx_power_dbm)(void *ctx);
    void *ctx;
} sw_mesh_uart_hal_t;

typedef struct {
    uint16_t len;
    uint8_t  state;                /* 1: a peer_state line (droppable) */
    char     data[SW_UART_EVT_MAX];
} sw_uart_evt_t;

typedef struct {
    uint16_t len;
    char     data[SW_MSG_MAX];
} sw_uart_reply_t;

/* An index queue: slots are filled once, only the small order[] array moves when an entry is taken from the middle. */
typedef struct {
    uint8_t order[SW_UART_EVT_DEPTH];
    uint8_t freel[SW_UART_EVT_DEPTH];
    uint8_t n, nfree;
} sw_uart_ix_t;

/* a command in the ring between the link task and the mesh task (compact: only what the mesh needs) */
typedef struct {
    uint8_t  kind;                 /* sw_cmd_kind_t */
    int32_t  rid;                  /* -1: none */
    uint8_t  mask;
    uint8_t  channel, tx_power_dbm, state_hz;
    uint32_t state_max_age_ms, peer_timeout_ms, announce_ms;
    char     to[SW_ID_MAX + 1];
    uint16_t data_len;
    uint8_t  data[SW_AIR_DATA_MAX];
} sw_uart_cmd_t;

typedef struct {
    bool     used, unicast;
    uint16_t seq;
    int32_t  rid;
} sw_uart_send_t;

typedef struct {
    uint32_t uart_drops;           /* peer_state lines dropped for UART pressure + radio frames refused at the door: status.uart_drops */
    uint32_t state_dropped;        /*   of which peer_state lines (queue pressure or an OTA pause flush) */
    uint32_t frames_refused;       /*   of which radio frames refused because the event queue had no room */
    uint32_t invalid_air;          /* received `data` that failed the second validation: dropped, never shown to the Pi */
    uint32_t paused_rx;            /* radio frames dropped while the mesh was paused for an OTA */
    uint32_t tick_deferred;        /* engine ticks postponed because the `peer lost` lines would not fit */
    uint32_t cmd_rejected;         /* submit() refused: the command ring was full */
    uint32_t lost_reliable;        /* a reliable line found no room: must stay 0 (admission control guarantees it) */
    uint32_t fmt_failed;           /* a formatter returned -1: must stay 0 (worst-case tests) */
    uint32_t lines_polled;
} sw_uart_stats_t;

typedef struct {
    sw_mesh_t           *mesh;
    sw_mesh_uart_hal_t   hal;
    sw_uart_stats_t      st;
    bool                 paused;
    bool                 resumed;          /* re-anchor the status schedule */
    uint32_t             next_status_ms;
    sw_uart_cmd_t        ring[SW_UART_CMD_DEPTH];
    uint8_t              ring_head, ring_n;
    sw_uart_ix_t         eix, rix;
    uint8_t              states;           /* peer_state lines queued */
    sw_uart_evt_t        evt[SW_UART_EVT_DEPTH];
    sw_uart_reply_t      rep[SW_UART_REPLY_DEPTH];
    sw_uart_send_t       send[SW_UART_SENDS_MAX];
    uint8_t              sends;
    sw_mj_doc_t          doc;              /* second validation of received data (mesh task only) */
    sw_uart_cmd_t        cur;              /* the command being executed (mesh task only) */
    char                 out[SW_MSG_MAX];  /* formatting scratch (mesh task only) */
} sw_mesh_uart_t;

/* The engine must be sw_mesh_init'ed with sw_mesh_uart_sink and this adapter as the sink context. */
extern const sw_mesh_sink_t sw_mesh_uart_sink;
/* hal may be NULL (single-threaded, no radio): then the configured values are the effective ones. */
void sw_mesh_uart_init(sw_mesh_uart_t *u, sw_mesh_t *mesh, const sw_mesh_uart_hal_t *hal);

/* ---- link task ---- */
/* Queue one parsed mesh command for the mesh task. false = the ring is full (the caller answers `busy`). */
bool sw_mesh_uart_submit(sw_mesh_uart_t *u, const sw_cmd_t *cmd);
/* The OTA barrier. true: queued peer_state lines are dropped (counted), the other queued lines are kept, sw_mesh_uart_poll
 * returns nothing and the mesh task stops (no tick, no radio TX, received frames dropped, commands answered busy) until false. */
void sw_mesh_uart_pause(sw_mesh_uart_t *u, bool paused);
/* Copy the next line to write into out (replies first). Returns its length, 0 if there is none (or paused). Never returns a
 * line longer than cap: such a line stays queued. */
int sw_mesh_uart_poll(sw_mesh_uart_t *u, char *out, size_t cap);
bool sw_mesh_uart_pending(sw_mesh_uart_t *u);

/* ---- mesh task ---- */
/* One loop: execute the queued commands, tick the engine, queue the 5 s status. */
void sw_mesh_uart_cycle(sw_mesh_uart_t *u);
/* A frame from the radio. Validated and counted by the engine; refused (uart_drops) when the queue has no room; dropped (paused_rx)
 * while paused. */
void sw_mesh_uart_radio_rx(sw_mesh_uart_t *u, const uint8_t src[SW_MAC_LEN], int8_t rssi, const uint8_t *buf, size_t len);

#ifdef __cplusplus
}
#endif
