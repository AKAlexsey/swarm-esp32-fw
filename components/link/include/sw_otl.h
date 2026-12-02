/* OTA decision logic, kept pure so it is unit-tested on the host. No ESP-IDF dependency. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SW_OTA_CHUNK_MIN 256
#define SW_OTA_CHUNK_MAX 4096
#define SW_BAUD_DEFAULT  115200

/* true if s is exactly 64 lower-case hex digits */
bool sw_otl_is_hex64(const char *s);

/* ^[A-Z0-9_]{1,16}$ */
bool sw_id_valid(const char *s);

/* B' = greatest of {115200, 230400, 460800, 921600} that is <= req. Returns false (reason "baud")
 * when req < 115200. */
bool sw_otl_select_baud(int64_t req, uint32_t *out);

typedef enum { SW_OTL_BEGIN_OK = 0, SW_OTL_BEGIN_SIZE, SW_OTL_BEGIN_BAUD } sw_otl_begin_t;

typedef struct {
    uint32_t size;
    uint32_t baud;    /* B' */
    uint16_t chunk;   /* C' (never raised above the request, never above SW_OTA_CHUNK_MAX) */
} sw_otl_params_t;

/* size must be 1..part_size ("size"), baud must be >= 115200 ("baud"); size is checked first. */
sw_otl_begin_t sw_otl_check_begin(int64_t size, uint32_t part_size, int64_t baud, int64_t chunk,
                                  sw_otl_params_t *out);

typedef struct {
    uint32_t size;
    uint16_t chunk;
    uint32_t expected;   /* next seq to accept */
    uint32_t received;   /* bytes written so far == expected * chunk, except after the last frame */
} sw_otl_xfer_t;

typedef enum {
    SW_OTL_WRITE,       /* seq == expected, valid length: write, then ACK */
    SW_OTL_REACK,       /* seq == expected - 1: ACK again, do not write */
    SW_OTL_NAK_SEQ,     /* anything else: NAK reason "seq" with expect = expected */
    SW_OTL_FATAL_SIZE,  /* seq == expected but the frame breaks the length rules: abort, "size" */
} sw_otl_decision_t;

void sw_otl_start(sw_otl_xfer_t *x, uint32_t size, uint16_t chunk);
sw_otl_decision_t sw_otl_decide(const sw_otl_xfer_t *x, uint32_t seq, uint32_t len);
void sw_otl_advance(sw_otl_xfer_t *x, uint32_t len);   /* after a successful write */

#ifdef __cplusplus
}
#endif
