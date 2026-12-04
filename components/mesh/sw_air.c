#include "sw_air.h"

#include <string.h>

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)(v >> 24);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool sw_air_type_is_ranging(uint8_t type)
{
    return type >= SW_AIR_RANGING_FIRST && type <= SW_AIR_RANGING_LAST;
}

bool sw_air_type_valid(uint8_t type)
{
    return type == SW_AIR_ANNOUNCE || type == SW_AIR_STATE || type == SW_AIR_MSG || sw_air_type_is_ranging(type);
}

bool sw_air_in_stream(uint8_t type, uint8_t flags)
{
    return type == SW_AIR_ANNOUNCE || type == SW_AIR_STATE ||
           (type == SW_AIR_MSG && (flags & SW_AIR_F_UNICAST) == 0);
}

bool sw_air_id_valid(const char *id)
{
    if (id == NULL) {
        return false;
    }
    for (size_t i = 0; i <= SW_ID_MAX; i++) {
        char c = id[i];
        if (c == '\0') {
            return true;
        }
        bool ok = (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_';
        if (!ok) {
            return false;
        }
    }
    return false;   /* longer than SW_ID_MAX */
}

sw_air_err_t sw_air_decode(const uint8_t *buf, size_t len, uint16_t swarm_id, sw_air_frame_t *out)
{
    if (buf == NULL || out == NULL || len < SW_AIR_HDR_MIN) {
        return SW_AIR_E_SHORT;
    }
    if (len > SW_AIR_FRAME_MAX) {
        return SW_AIR_E_LONG;
    }
    if (get16(buf) != swarm_id) {
        return SW_AIR_E_SWARM;
    }
    if (buf[2] != SW_AIR_VERSION) {
        return SW_AIR_E_VERSION;
    }
    if (!sw_air_type_valid(buf[3])) {
        return SW_AIR_E_TYPE;
    }
    size_t id_len = buf[7];
    if (id_len > SW_ID_MAX || SW_AIR_HDR_MIN + id_len > len) {
        return SW_AIR_E_ID;
    }
    memset(out, 0, sizeof *out);
    out->type  = buf[3];
    out->flags = buf[4];
    out->seq   = get16(buf + 5);
    memcpy(out->id, buf + SW_AIR_HDR_MIN, id_len);
    out->id[id_len] = '\0';
    if (strlen(out->id) != id_len || !sw_air_id_valid(out->id)) {      /* an embedded NUL is malformed */
        return SW_AIR_E_ID;
    }
    const uint8_t *p = buf + SW_AIR_HDR_MIN + id_len;
    size_t n = len - SW_AIR_HDR_MIN - id_len;

    switch (out->type) {
    case SW_AIR_ANNOUNCE:
        if (n != SW_AIR_ANN_PAYLOAD) {
            return SW_AIR_E_PAYLOAD;
        }
        out->mesh_time_ms = get32(p);
        out->caps = get16(p + 4);
        break;
    case SW_AIR_STATE:
        if (n < SW_AIR_STATE_HDR) {
            return SW_AIR_E_PAYLOAD;
        }
        out->age_ms = get16(p);
        out->data = p + SW_AIR_STATE_HDR;
        out->len = n - SW_AIR_STATE_HDR;
        if (out->len > SW_AIR_STATE_MAX) {      /* a frame this firmware never sends (a short id would leave room for it) */
            return SW_AIR_E_PAYLOAD;
        }
        break;
    default:   /* MSG and the reserved ranging types: opaque payload */
        out->data = p;
        out->len = n;
        if (n > SW_AIR_PAYLOAD_MAX) {
            return SW_AIR_E_PAYLOAD;
        }
        break;
    }
    return SW_AIR_OK;
}

int sw_air_encode(uint8_t *buf, size_t cap, uint16_t swarm_id, const sw_air_frame_t *f)
{
    if (buf == NULL || f == NULL || !sw_air_type_valid(f->type) || !sw_air_id_valid(f->id)) {
        return -(int)SW_AIR_E_ARG;
    }
    size_t id_len = strlen(f->id);
    size_t body;
    switch (f->type) {
    case SW_AIR_ANNOUNCE:
        body = SW_AIR_ANN_PAYLOAD;
        break;
    case SW_AIR_STATE:
        if (f->len > SW_AIR_STATE_MAX || (f->len > 0 && f->data == NULL)) {
            return -(int)SW_AIR_E_ARG;
        }
        body = SW_AIR_STATE_HDR + f->len;
        break;
    default:
        if (f->len > SW_AIR_PAYLOAD_MAX || (f->len > 0 && f->data == NULL)) {
            return -(int)SW_AIR_E_ARG;
        }
        body = f->len;
        break;
    }
    size_t total = SW_AIR_HDR_MIN + id_len + body;
    if (total > cap || total > SW_AIR_FRAME_MAX) {
        return -(int)SW_AIR_E_ARG;
    }
    put16(buf, swarm_id);
    buf[2] = SW_AIR_VERSION;
    buf[3] = f->type;
    buf[4] = f->flags;
    put16(buf + 5, f->seq);
    buf[7] = (uint8_t)id_len;
    memcpy(buf + SW_AIR_HDR_MIN, f->id, id_len);
    uint8_t *p = buf + SW_AIR_HDR_MIN + id_len;
    switch (f->type) {
    case SW_AIR_ANNOUNCE:
        put32(p, f->mesh_time_ms);
        put16(p + 4, f->caps);
        break;
    case SW_AIR_STATE:
        put16(p, f->age_ms);
        if (f->len > 0) {
            memcpy(p + SW_AIR_STATE_HDR, f->data, f->len);
        }
        break;
    default:
        if (f->len > 0) {
            memcpy(p, f->data, f->len);
        }
        break;
    }
    return (int)total;
}
