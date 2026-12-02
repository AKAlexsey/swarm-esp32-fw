/* ESP-IDF side of the OTA state machine (sw_session drives it through sw_hal_t). */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Contract 5.6: a pending-verify image is rolled back if it is not confirmed within this time after boot. */
#define OTA_CONFIRM_DEADLINE_MS 30000

/* Arms the 30 s rollback deadline (esp_timer, independent of UART activity) when the running image is
 * PENDING_VERIFY. Call once, early in app_main. */
void ota_backend_init(void);

bool     ota_be_pending(void);
uint32_t ota_be_part_size(void);                 /* size of the slot a new image would go to, 0 if none */
bool     ota_be_begin(uint32_t size);            /* esp_ota_begin(OTA_WITH_SEQUENTIAL_WRITES) */
bool     ota_be_write(const uint8_t *data, size_t n);
void     ota_be_abort(void);                     /* esp_ota_abort, idempotent */
/* esp_ota_end -> store hash -> esp_ota_set_boot_partition -> verify. On ANY failure the boot partition and the
 * stored hash are restored and false is returned (the OTA handle is closed either way). */
bool     ota_be_commit(const char *sha256_hex);
bool     ota_be_confirm(void);                   /* mark valid, cancel rollback + timer */

void ota_be_sha_start(void);
void ota_be_sha_update(const uint8_t *data, size_t n);
void ota_be_sha_finish_hex(char out[65]);

#ifdef __cplusplus
}
#endif
