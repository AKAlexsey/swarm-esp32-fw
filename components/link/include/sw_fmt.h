/* JSON-line writers for every ESP32 -> Pi message. Pure C.
 * Every function writes one complete line ('\n'-terminated, NOT NUL-terminated beyond len) into buf and
 * returns its length, or -1 if it does not fit in cap (never writes past cap). The firmware always passes
 * SW_MSG_MAX (512, the contract line limit). */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sw_mesh.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SW_MSG_MAX 512

/* Identity block shared by hello and info. */
typedef struct {
    char fw[32];
    char sha256[65];     /* "" when unknown */
    char id[17];         /* "" when never set */
    char mac[18];        /* "AA:BB:CC:DD:EE:FF" */
    char partition[17];  /* "ota_0" / "ota_1" (an IDF partition label is up to 16 chars) */
    bool ota_pending;
    char reset[16];      /* hello only */
    bool mesh;           /* the mesh commands are served: `caps` is ["ota","mesh"], else ["ota"]. The session sets it, not the identity layer */
} sw_ident_t;

/* rid < 0 means "no rid". Otherwise it is appended as "rid":N. */
int sw_fmt_hello(char *buf, size_t cap, const sw_ident_t *id);
int sw_fmt_info(char *buf, size_t cap, const sw_ident_t *id, uint32_t uptime_ms, int64_t rid);
int sw_fmt_pong(char *buf, size_t cap, uint32_t uptime_ms, int64_t rid);
int sw_fmt_id(char *buf, size_t cap, const char *id, int64_t rid);
int sw_fmt_rebooting(char *buf, size_t cap, int64_t rid);

/* {"evt":"error","reason":R[,"cmd":C][,"field":F][,"rid":N]}; cmd is JSON-escaped and truncated at a
 * UTF-8 boundary to SW_FMT_CMD_ECHO_MAX bytes so the line always fits. NULL = omit. */
#define SW_FMT_CMD_ECHO_MAX 64
int sw_fmt_error(char *buf, size_t cap, const char *reason, const char *cmd, const char *field, int64_t rid);

int sw_fmt_ota_ready(char *buf, size_t cap, uint32_t baud, uint32_t chunk, int64_t rid);
int sw_fmt_ota_error(char *buf, size_t cap, const char *reason, int64_t rid);
int sw_fmt_ota_ack(char *buf, size_t cap, uint32_t seq);
/* expect < 0: omit */
int sw_fmt_ota_nak(char *buf, size_t cap, uint32_t seq, const char *reason, int64_t expect);
int sw_fmt_ota_ok(char *buf, size_t cap, int64_t rid);
int sw_fmt_ota_aborted(char *buf, size_t cap, int64_t rid);
int sw_fmt_ota_confirmed(char *buf, size_t cap, int64_t rid);

/* Mesh writers receive validated identifiers and opaque JSON objects. The UART adapter validates received objects
 * again, including physical-line framing, before these raw serialized bytes may be embedded. */
int sw_fmt_mesh_config(char *buf, size_t cap, const sw_mesh_cfg_t *cfg, int power_dbm, int64_t rid);
int sw_fmt_sent(char *buf, size_t cap, uint16_t seq, bool ok, const char *reason, int64_t rid);
/* `rx` (state false) and `peer_state` (state true). `to` is only written into `rx`: "*" for a broadcast, our own id for a message sent to us
 * alone (contract 8.2); `peer_state` ignores it (pass NULL). */
int sw_fmt_mesh_packet(char *buf, size_t cap, bool state, const char *id, const char *to, const char *mac, int rssi,
                       uint16_t seq_or_age, const uint8_t *data, size_t len);
int sw_fmt_peer(char *buf, size_t cap, const char *id, const char *mac, bool joined);
int sw_fmt_dup_id(char *buf, size_t cap, const char *id, const char *mac);
/* `peers`: one snapshot, written as 1..N numbered lines {"evt":"peers","part":P,"parts":N,"peers":[...][,"rid":R]} (contract 8.1a), every
 * line at most `cap` (512) bytes. begin() takes the snapshot and plans the parts (false: not even one entry fits in cap, or the
 * table is corrupt); then call _line until _done. An empty table is one line, part 1 of 1. Every line is the same reply: the same
 * rid, the same ages, the same N. A cap smaller than the one given to begin() can make _line return -1. */
typedef struct {
    uint8_t  order[SW_PEERS_MAX];  /* peer table indexes: active first, then lost, each most recently heard first */
    uint32_t age[SW_PEERS_MAX];    /* ms since the last frame, by position in order[]: read once, at begin() */
    uint8_t  cut[SW_PEERS_MAX + 2];/* part k (0-based) holds the entries cut[k] .. cut[k+1]-1 of order[] */
    uint8_t  n;                    /* entries */
    uint8_t  part, parts;          /* parts already written, parts planned (N); 0 planned = begin() failed */
    int64_t  rid;                  /* < 0: none */
} sw_peers_view_t;
bool sw_fmt_peers_begin(sw_peers_view_t *v, const sw_mesh_t *mesh, size_t cap, int64_t rid);
int sw_fmt_peers_line(char *buf, size_t cap, const sw_mesh_t *mesh, sw_peers_view_t *v);
bool sw_fmt_peers_done(const sw_peers_view_t *v);
int sw_fmt_status(char *buf, size_t cap, const sw_mesh_t *mesh, uint32_t uart_drops,
                   int power_dbm, uint32_t uptime_ms, int64_t rid);
void sw_fmt_mac(char out[18], const uint8_t mac[SW_MAC_LEN]);

#ifdef __cplusplus
}
#endif
