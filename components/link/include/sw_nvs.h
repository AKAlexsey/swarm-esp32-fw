/* NVS start-up policy, kept pure so it is unit-tested on the host. No ESP-IDF dependency. */
#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Values of ESP_ERR_NVS_NO_FREE_PAGES / ESP_ERR_NVS_NEW_VERSION_FOUND (ESP_ERR_NVS_BASE 0x1100 + 0x0d / 0x10).
 * identity.c static-asserts them against the real macros. */
#define SW_NVS_ERR_NO_FREE_PAGES    0x110d
#define SW_NVS_ERR_NEW_VERSION      0x1110

/* May the NVS partition be erased after nvs_flash_init() returned `err`?  Only for the two documented "the
 * partition is unusable, wipe it and start over" results. Any other error (flash read failure, bad partition
 * table, out of memory, ...) must NOT destroy the stored drone id: the firmware runs without persistence instead. */
bool sw_nvs_wipe_allowed(int err);

#ifdef __cplusplus
}
#endif
