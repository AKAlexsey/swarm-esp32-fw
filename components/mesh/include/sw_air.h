/* Air frame codec: the ESP-NOW payload exchanged between two swarm firmwares (NOT the Pi contract).
 * Pure C, no ESP-IDF dependency, no allocation. Byte order and layout are explicit (little endian); frames are
 * written and read field by field, never by casting a struct onto the buffer. Decoding is total: any input of
 * any length yields either a valid frame or an error code, and never reads out of bounds.
 *
 * Frame (SW_AIR_VERSION 2), at most SW_AIR_FRAME_MAX = 250 bytes (the ESP-NOW v1 limit). Every frame carries the
 * sender's drone id (contract section 10), so the header is 8 + id_len bytes, 8..24:
 *    off  len  field
 *     0    2   swarm_id  u16 LE   frames of another swarm are dropped
 *     2    1   version   u8       SW_AIR_VERSION (2). Version 1 frames (7-byte header, no sender id) are rejected
 *     3    1   type      u8       sw_air_type_t
 *     4    1   flags     u8       SW_AIR_F_*
 *     5    2   seq       u16 LE   see below
 *     7    1   id_len    u8       0..16
 *     8   id_len  id      [A-Z0-9_]*, no terminator. An empty id is only sent by a node that does not require one
 *   8+id_len  n  payload          n = frame length - 8 - id_len, 0..SW_AIR_PAYLOAD_MAX
 * The sender is identified by the source MAC the radio reports AND by this id. Frames from another MAC that carry
 * the id of an active peer are ignored by the engine (contract 8.3, "dup_id").
 *
 * seq: ANNOUNCE, STATE and broadcast MSG share ONE per-sender counter (the "broadcast stream"), so a gap seen by a
 * receiver means lost frames. A unicast MSG carries a separate per-sender unicast counter instead (not part of the
 * stream: the MAC layer acknowledges and retries unicast). Ranging frames carry seq 0 and are not in the stream.
 *
 * Payloads:
 *   ANNOUNCE     mesh_time u32 LE | caps u16 LE      (exactly 6 bytes; the id is in the header)
 *   STATE        age_ms u16 LE | blob[0..SW_AIR_STATE_MAX]    age_ms: how old the blob was when it was put on air
 *   MSG          opaque, 0..SW_AIR_PAYLOAD_MAX   flag SW_AIR_F_UNICAST: addressed to one peer
 *   0x10..0x1F   reserved for ranging (0x10..0x14 named), opaque to this layer, handed to sw_ranging
 *
 * Size budget: the limits below are the ones that hold for the longest id (16 characters), so a frame never
 * overflows 250 bytes whatever the sender's id is. The contract limit of 180 bytes of `data` (SW_AIR_DATA_MAX)
 * fits with 44 bytes to spare: STATE = 24 + 2 + 180 = 206 bytes. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SW_AIR_VERSION      2
#define SW_AIR_FRAME_MAX    250                              /* ESP-NOW v1 payload limit */
#define SW_ID_MAX           16                               /* drone id, [A-Z0-9_]{0,16} (contract v1: set_id) */
#define SW_AIR_HDR_MIN      8                                /* swarm, version, type, flags, seq, id_len (empty id) */
#define SW_AIR_HDR_MAX      (SW_AIR_HDR_MIN + SW_ID_MAX)     /* 24: with the longest id */
#define SW_AIR_PAYLOAD_MAX  (SW_AIR_FRAME_MAX - SW_AIR_HDR_MAX)   /* 226, whatever the id length */
#define SW_AIR_STATE_HDR    2                                /* age_ms */
#define SW_AIR_STATE_MAX    (SW_AIR_PAYLOAD_MAX - SW_AIR_STATE_HDR)   /* 224 */
#define SW_AIR_ANN_PAYLOAD  6                                /* mesh_time + caps */
#define SW_AIR_DATA_MAX     180                              /* contract 8.1/8.2: `data` of send / set_state, serialized */
#define SW_MAC_LEN          6

typedef enum {
    SW_AIR_ANNOUNCE      = 0x01,
    SW_AIR_STATE         = 0x02,
    SW_AIR_MSG           = 0x03,
    /* SW_AIR_RANGING_FIRST..LAST (0x10..0x1F) is the block reserved for ranging; these are the ones named so far.
     * The whole block decodes as "reserved" and goes to sw_ranging; the unnamed values are counted as "other". */
    SW_AIR_RANGE_POLL    = 0x10,
    SW_AIR_RANGE_RESP    = 0x11,
    SW_AIR_RANGE_FINAL   = 0x12,
    SW_AIR_RANGE_REPORT  = 0x13,
    SW_AIR_RANGE_SCHED   = 0x14     /* ranging schedule / slot frame */
} sw_air_type_t;

#define SW_AIR_RANGING_FIRST 0x10
#define SW_AIR_RANGING_LAST  0x1F

#define SW_AIR_F_UNICAST     0x01   /* MSG: addressed to one peer (else broadcast) */
#define SW_AIR_F_TIME_VALID  0x02   /* ANNOUNCE: the sender's mesh time is synchronised (see sw_timebase) */

#define SW_AIR_CAP_RANGING   0x0001 /* ANNOUNCE caps bit 0: ranging capable (0 until a UWB implementation exists) */

typedef enum {
    SW_AIR_OK = 0,
    SW_AIR_E_SHORT,      /* shorter than the fixed header (8 bytes) */
    SW_AIR_E_LONG,       /* longer than SW_AIR_FRAME_MAX */
    SW_AIR_E_SWARM,      /* another swarm id */
    SW_AIR_E_VERSION,    /* unknown air version */
    SW_AIR_E_TYPE,       /* unknown type */
    SW_AIR_E_ID,         /* sender id malformed: id_len above 16, longer than the frame, or characters outside [A-Z0-9_] */
    SW_AIR_E_PAYLOAD,    /* payload malformed for this type */
    SW_AIR_E_ARG         /* encode: bad argument or output buffer too small */
} sw_air_err_t;

typedef struct {
    uint8_t        type;
    uint8_t        flags;
    uint16_t       seq;
    char           id[SW_ID_MAX + 1];   /* the sender's id, every frame. NUL-terminated, "" allowed */
    /* ANNOUNCE */
    uint32_t       mesh_time_ms;
    uint16_t       caps;
    /* STATE */
    uint16_t       age_ms;
    /* STATE blob, MSG payload, reserved-frame payload. On decode it points into the input buffer and is valid
     * only as long as that buffer is. */
    const uint8_t *data;
    size_t         len;
} sw_air_frame_t;

/* Parse buf[0..len). Returns SW_AIR_OK and fills *out, or an error (out is then unspecified). */
sw_air_err_t sw_air_decode(const uint8_t *buf, size_t len, uint16_t swarm_id, sw_air_frame_t *out);
/* Serialise *f into buf[0..cap). Returns the frame length (>0), or -(int)sw_air_err_t. */
int sw_air_encode(uint8_t *buf, size_t cap, uint16_t swarm_id, const sw_air_frame_t *f);

bool sw_air_type_valid(uint8_t type);
bool sw_air_type_is_ranging(uint8_t type);
/* true if the frame takes part in the per-sender broadcast stream (its seq can reveal loss) */
bool sw_air_in_stream(uint8_t type, uint8_t flags);
/* "" or 1..16 characters from [A-Z0-9_]; NUL-terminated inside SW_ID_MAX + 1 bytes */
bool sw_air_id_valid(const char *id);

static inline bool sw_mac_equal(const uint8_t *a, const uint8_t *b)
{
    for (int i = 0; i < SW_MAC_LEN; i++) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}
/* byte-wise (big-endian) order: <0, 0, >0 */
static inline int sw_mac_cmp(const uint8_t *a, const uint8_t *b)
{
    for (int i = 0; i < SW_MAC_LEN; i++) {
        if (a[i] != b[i]) {
            return a[i] < b[i] ? -1 : 1;
        }
    }
    return 0;
}

#ifdef __cplusplus
}
#endif
