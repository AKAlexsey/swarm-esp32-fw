/* Parsing and strict validation of one Pi -> ESP32 control line. Pure C. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sw_mj.h"
#include "sw_mesh_cfg.h"
#include "sw_air.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SW_CMD_INFO = 1,
    SW_CMD_PING,
    SW_CMD_SET_ID,
    SW_CMD_REBOOT,
    SW_CMD_OTA_BEGIN,
    SW_CMD_OTA_END,
    SW_CMD_OTA_ABORT,
    SW_CMD_OTA_CONFIRM,
    SW_CMD_MESH_CONFIG,
    SW_CMD_SEND,
    SW_CMD_SET_STATE,
    SW_CMD_PEERS,
    SW_CMD_STATUS,
} sw_cmd_kind_t;

typedef struct {
    sw_cmd_kind_t kind;
    int64_t       rid;          /* -1 if absent */
    char          id[17];       /* set_id (already validated) */
    int64_t       size;         /* ota_begin: type-checked only; range is checked by sw_otl_check_begin */
    char          sha256[65];   /* ota_begin: 64 lower-case hex, validated */
    int64_t       baud;         /* ota_begin: type-checked only */
    int64_t       chunk;        /* ota_begin: 256..4096, validated */
    uint8_t       mesh_mask;    /* mesh_config: the fields present, SW_MESH_CFG_*; each one is range-checked. The cross-check
                                   peer_timeout_ms >= 2 * announce_ms needs the running values: the mesh task does it */
    sw_mesh_cfg_t mesh;         /* mesh_config: only the fields named in mesh_mask are meaningful */
    char          to[SW_ID_MAX + 1];   /* send: a peer id (validated) or "*" */
    uint8_t       data[SW_AIR_DATA_MAX];   /* send / set_state: the raw serialized `data` object, as the Pi wrote it */
    size_t        data_len;     /* send / set_state: serialized length of `data`. May exceed SW_AIR_DATA_MAX: the bytes are then
                                   not kept, and the caller answers with the command-specific too_big */
} sw_cmd_t;

typedef enum {
    SW_PERR_NONE = 0,
    SW_PERR_BAD_JSON,      /* not JSON, or JSON that is not an object */
    SW_PERR_UNKNOWN_CMD,
    SW_PERR_BAD_ARG,
} sw_perr_kind_t;

typedef struct {
    sw_perr_kind_t kind;
    bool           has_cmd;     /* cmd name is known/valid to echo */
    char           cmd[SW_MJ_POOL];
    const char    *field;       /* bad_arg: static string */
    int64_t        rid;         /* valid rid found in the line, else -1 */
} sw_perr_t;

#define SW_MESH_CFG_CHANNEL  (1u << 0)
#define SW_MESH_CFG_POWER    (1u << 1)
#define SW_MESH_CFG_HZ       (1u << 2)
#define SW_MESH_CFG_AGE      (1u << 3)
#define SW_MESH_CFG_TIMEOUT  (1u << 4)
#define SW_MESH_CFG_ANNOUNCE (1u << 5)

#define SW_RID_MAX 2147483647LL

/* Returns SW_PERR_NONE and fills *out, or an error kind and fills *err.
 * Order of checks: JSON syntax, object, "cmd" (missing / not a string -> bad_arg field "cmd"),
 * known command (else unknown_cmd), "rid" (present but not an int 0..2^31-1 -> bad_arg field "rid"),
 * then the command's own fields in the order documented in the contract. Unknown extra fields are ignored. */
sw_perr_kind_t sw_cmd_parse(sw_mj_doc_t *scratch, const char *line, size_t len, sw_cmd_t *out, sw_perr_t *err);

const char *sw_perr_reason(sw_perr_kind_t k);   /* "bad_json" | "unknown_cmd" | "bad_arg" */
const char *sw_cmd_name(sw_cmd_kind_t k);       /* the wire name ("mesh_config", ...), "" for an unknown kind */

#ifdef __cplusplus
}
#endif
