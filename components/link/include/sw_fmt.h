/* JSON-line writers for every ESP32 -> Pi message. Pure C.
 * Every function writes one complete line ('\n'-terminated, NOT NUL-terminated beyond len) into buf and
 * returns its length, or -1 if it does not fit in cap (never writes past cap). The firmware always passes
 * SW_MSG_MAX (512, the contract line limit). */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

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

#ifdef __cplusplus
}
#endif
