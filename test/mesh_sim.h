/* Deterministic multi-node "air" for the mesh tests: N real sw_mesh engines connected by a simulated radio with a
 * global clock, per-node clock offsets, seeded random loss and fixed delay + jitter. No threads, no real time. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sw_mesh.h"

#define SIM_MAX_NODES    8
#define SIM_MAX_INFLIGHT 4096
#define SIM_EVENTS       256

typedef enum { EV_JOIN = 1, EV_LEAVE, EV_ID, EV_MSG, EV_STATE, EV_DUP_ID } sim_ev_kind_t;

typedef struct {
    sim_ev_kind_t kind;
    uint32_t      at;               /* global ms */
    uint8_t       mac[SW_MAC_LEN];
    char          id[SW_ID_MAX + 1];
    bool          unicast;
    size_t        len;
    uint16_t      age_ms;
} sim_event_t;

struct sim_air;

typedef struct {
    struct sim_air *air;
    int             idx;
    uint8_t         mac[SW_MAC_LEN];
    sw_mesh_t       m;
    uint32_t        clock_off;      /* local ms = global ms + clock_off */
    bool            down;           /* powered off: no ticks, hears nothing */
    int             joins, leaves, id_changes, msgs_uni, msgs_bcast, states, dup_ids;
    int             sent_ok, sent_fail;
    uint16_t        last_sent_seq;
    bool            last_sent_uni;
    sw_sent_reason_t last_sent_reason;
    int             states_from[SIM_MAX_NODES];     /* on_state count per sender index */
    int             msgs_from[SIM_MAX_NODES];
    uint8_t         last_msg[SW_AIR_PAYLOAD_MAX];
    size_t          last_msg_len;
    uint8_t         last_state[SW_AIR_STATE_MAX];
    size_t          last_state_len;
    uint16_t        last_state_age;
    sim_event_t     ev[SIM_EVENTS];
    int             nev;
} sim_node_t;

typedef struct {
    uint32_t at;                    /* delivery time (global) */
    int      from, to;              /* to == -1: unicast status only goes to `from` */
    bool     status_only, status_ok;
    uint16_t len;
    uint8_t  data[SW_AIR_FRAME_MAX];
} sim_flight_t;

typedef struct sim_air {
    uint32_t      t;                /* global ms */
    int           n;
    sim_node_t    node[SIM_MAX_NODES];
    uint32_t      rng;
    unsigned      loss_pct;         /* default per-link loss */
    uint8_t       link_loss[SIM_MAX_NODES][SIM_MAX_NODES];   /* 0..100, overrides loss_pct when 255 is not set */
    bool          link_set[SIM_MAX_NODES][SIM_MAX_NODES];
    bool          drop_status[SIM_MAX_NODES]; /* deliberately lose callbacks from one node */
    uint32_t      delay_ms, jitter_ms;
    sim_flight_t  q[SIM_MAX_INFLIGHT];
    int           nq;
    long          sent_frames, delivered_frames, dropped_frames;
    sw_mesh_cfg_t cfg;              /* config used by sim_node_boot */
} sim_air_t;

/* nodes 0..n-1 get MAC 02:00:00:00:00:(0x10+i) unless the caller edits node[i].mac before sim_boot_all. */
void sim_init(sim_air_t *a, int n, uint32_t seed);
void sim_boot_node(sim_air_t *a, int i);          /* (re)initialise engine i: a node reset */
void sim_boot_all(sim_air_t *a);
void sim_set_ids(sim_air_t *a);                   /* DRONE_1.. for every node */
void sim_run(sim_air_t *a, uint32_t ms, uint32_t step_ms);
/* like sim_run, but node `feeder` gets set_state(blob) every `every_ms` while it runs */
void sim_run_feeding(sim_air_t *a, uint32_t ms, uint32_t step_ms, int feeder, uint32_t every_ms);
uint32_t sim_rand(sim_air_t *a);
uint32_t sim_local(const sim_air_t *a, int i);
int  sim_index_of(const sim_air_t *a, const uint8_t *mac);
