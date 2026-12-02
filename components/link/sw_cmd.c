#include "sw_cmd.h"

#include <string.h>

#include "sw_otl.h"

static const struct { const char *name; sw_cmd_kind_t kind; } k_cmds[] = {
    { "info", SW_CMD_INFO },
    { "ping", SW_CMD_PING },
    { "set_id", SW_CMD_SET_ID },
    { "reboot", SW_CMD_REBOOT },
    { "ota_begin", SW_CMD_OTA_BEGIN },
    { "ota_end", SW_CMD_OTA_END },
    { "ota_abort", SW_CMD_OTA_ABORT },
    { "ota_confirm", SW_CMD_OTA_CONFIRM },
};

const char *sw_perr_reason(sw_perr_kind_t k)
{
    switch (k) {
    case SW_PERR_BAD_JSON: return "bad_json";
    case SW_PERR_UNKNOWN_CMD: return "unknown_cmd";
    case SW_PERR_BAD_ARG: return "bad_arg";
    default: return "";
    }
}

static sw_perr_kind_t fail_arg(sw_perr_t *err, const char *name, const char *field)
{
    err->kind = SW_PERR_BAD_ARG;
    if (name) {
        err->has_cmd = true;
        strncpy(err->cmd, name, sizeof err->cmd - 1);
        err->cmd[sizeof err->cmd - 1] = '\0';
    }
    err->field = field;
    return SW_PERR_BAD_ARG;
}

static const sw_mj_field_t *need(const sw_mj_doc_t *d, const char *key, sw_mj_type_t type)
{
    const sw_mj_field_t *f = sw_mj_find(d, key);
    return (f && f->type == type) ? f : NULL;
}

sw_perr_kind_t sw_cmd_parse(sw_mj_doc_t *doc, const char *line, size_t len, sw_cmd_t *out, sw_perr_t *err)
{
    memset(err, 0, sizeof *err);
    err->rid = -1;
    memset(out, 0, sizeof *out);
    out->rid = -1;

    if (sw_mj_parse(doc, line, len) != SW_MJ_OK) {
        err->kind = SW_PERR_BAD_JSON;
        return SW_PERR_BAD_JSON;
    }

    /* a valid rid is echoed even in error replies */
    const sw_mj_field_t *rid = sw_mj_find(doc, "rid");
    bool rid_ok = rid && rid->type == SW_MJ_INT && !rid->ovf && rid->i >= 0 && rid->i <= SW_RID_MAX;
    if (rid_ok) {
        err->rid = rid->i;
    }

    const sw_mj_field_t *cmd = need(doc, "cmd", SW_MJ_STR);
    if (!cmd) {
        return fail_arg(err, NULL, "cmd");
    }

    sw_cmd_kind_t kind = 0;
    for (size_t i = 0; i < sizeof k_cmds / sizeof k_cmds[0]; i++) {
        if (strcmp(cmd->s, k_cmds[i].name) == 0) {
            kind = k_cmds[i].kind;
            break;
        }
    }
    if (!kind) {
        err->kind = SW_PERR_UNKNOWN_CMD;
        err->has_cmd = true;
        strncpy(err->cmd, cmd->s, sizeof err->cmd - 1);
        return SW_PERR_UNKNOWN_CMD;
    }
    const char *name = cmd->s;

    if (rid && !rid_ok) {
        return fail_arg(err, name, "rid");
    }
    out->kind = kind;
    out->rid = rid_ok ? rid->i : -1;

    switch (kind) {
    case SW_CMD_SET_ID: {
        const sw_mj_field_t *id = need(doc, "id", SW_MJ_STR);
        if (!id || id->slen != strlen(id->s) || !sw_id_valid(id->s)) {
            return fail_arg(err, name, "id");
        }
        strcpy(out->id, id->s);   /* validated: <= 16 chars */
        break;
    }
    case SW_CMD_OTA_BEGIN: {
        const sw_mj_field_t *size = need(doc, "size", SW_MJ_INT);
        if (!size) return fail_arg(err, name, "size");
        const sw_mj_field_t *sha = need(doc, "sha256", SW_MJ_STR);
        if (!sha || !sw_otl_is_hex64(sha->s)) return fail_arg(err, name, "sha256");
        const sw_mj_field_t *baud = need(doc, "baud", SW_MJ_INT);
        if (!baud) return fail_arg(err, name, "baud");
        const sw_mj_field_t *chunk = need(doc, "chunk", SW_MJ_INT);
        if (!chunk || chunk->i < SW_OTA_CHUNK_MIN || chunk->i > SW_OTA_CHUNK_MAX) {
            return fail_arg(err, name, "chunk");
        }
        out->size = size->i;
        strcpy(out->sha256, sha->s);
        out->baud = baud->i;
        out->chunk = chunk->i;
        break;
    }
    default:
        break;
    }
    return SW_PERR_NONE;
}
