/* Protocol session: ties the parser, command validation, the OTA state machine and the reply writers
 * together. All hardware access goes through sw_hal_t, so the very same code runs on the ESP32 and in
 * the host unit tests / host simulator. Pure C, no ESP-IDF dependency. Not thread-safe: one task owns it. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sw_cmd.h"
#include "sw_fmt.h"
#include "sw_lp.h"
#include "sw_otl.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SW_OTA_SILENCE_MS 10000

typedef struct {
    /* --- transport (UART0) --- */
    void     (*tx)(void *ctx, const uint8_t *buf, size_t n);   /* blocking write */
    void     (*tx_drain)(void *ctx);                           /* uart_wait_tx_done */
    void     (*set_baud)(void *ctx, uint32_t baud);
    void     (*rx_flush)(void *ctx);                           /* drop unread input */
    uint32_t (*now_ms)(void *ctx);                             /* monotonic ms (wraps at 2^32) */

    /* --- identity --- */
    void (*get_ident)(void *ctx, sw_ident_t *out);
    bool (*set_id)(void *ctx, const char *id);                 /* persist, true on success */
    void (*reboot)(void *ctx);                                 /* esp_restart(); host: record + stop */

    /* --- OTA backend --- */
    uint32_t (*ota_part_size)(void *ctx);                      /* size of the slot to write, 0 if none */
    bool (*ota_pending)(void *ctx);                            /* running image is PENDING_VERIFY */
    bool (*ota_begin)(void *ctx, uint32_t size);               /* esp_ota_begin(SEQUENTIAL) */
    bool (*ota_write)(void *ctx, const uint8_t *data, size_t n);
    void (*ota_abort)(void *ctx);                              /* esp_ota_abort + forget state */
    /* esp_ota_end, store hash, set boot partition (+ verify, roll back on failure). false = "write" */
    bool (*ota_commit)(void *ctx, const char *sha256_hex);
    bool (*confirm)(void *ctx);                                /* mark app valid, cancel rollback */

    /* --- incremental SHA-256 over the received image --- */
    void (*sha_start)(void *ctx);
    void (*sha_update)(void *ctx, const uint8_t *data, size_t n);
    void (*sha_finish_hex)(void *ctx, char out[65]);

} sw_hal_t;

/* The mesh side of protocol v2, installed with sw_session_set_mesh(). Without it every mesh command answers `busy`. */
typedef struct {
    /* Hand one validated mesh command (mesh_config, send, set_state, peers, status) to the mesh side. It never blocks; the
     * reply (if any) comes later through the mesh line queue. false = not accepted (no radio, queue full): `busy`. */
    bool (*cmd)(void *ctx, const sw_cmd_t *cmd);
    /* true from ota_begin (before `ota_ready` is written) until the OTA ends in ota_error / ota_aborted / a timeout: the mesh
     * is paused, so no mesh line may reach the UART and no radio frame is sent. Not called when a reboot ends the OTA. */
    void (*pause)(void *ctx, bool paused);
    /* Optional (NULL = up). true while the mesh really runs (the radio came up); false = the radio bring-up failed: `hello` and `info`
     * then say caps ["ota"] and every mesh command answers `busy`. Must be final before sw_session_send_hello(). */
    bool (*up)(void *ctx);
} sw_mesh_link_t;

typedef struct {
    const sw_hal_t *hal;
    void           *hctx;
    const sw_mesh_link_t *mesh;
    void           *mctx;
    sw_lp_t         lp;
    sw_mj_doc_t     doc;
    char            out[SW_MSG_MAX];

    bool            ota_active;
    sw_otl_xfer_t   xfer;
    char            sha_expect[65];
    uint32_t        cur_baud;
    uint32_t        last_rx_ms;
} sw_session_t;

void sw_session_init(sw_session_t *s, const sw_hal_t *hal, void *hctx);
void sw_session_set_mesh(sw_session_t *s, const sw_mesh_link_t *mesh, void *mctx);
void sw_session_send_hello(sw_session_t *s);              /* once, right after boot, at 115200 */
void sw_session_feed(sw_session_t *s, const uint8_t *data, size_t n);
void sw_session_tick(sw_session_t *s);                    /* call at least every ~100 ms */
bool sw_session_ota_active(const sw_session_t *s);
uint32_t sw_session_baud(const sw_session_t *s);

#ifdef __cplusplus
}
#endif
