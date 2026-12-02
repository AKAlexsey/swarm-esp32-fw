/* Device identity: firmware version, MAC, drone id (NVS), running partition, and the per-slot image hash. */
#pragma once
#include <stdbool.h>

#include "esp_partition.h"
#include "sw_fmt.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Best effort: a missing or corrupt NVS never prevents boot or hello (id is then ""). */
void identity_init(void);

/* Fill hello/info fields. ota_pending is read live. */
void identity_fill(sw_ident_t *out);

/* Validate-and-persist. Returns false when NVS is unavailable or the write/commit fails. */
bool identity_set_id(const char *id);

/* Store the SHA-256 of the whole image file (64 lower-case hex) for `target`, bound to the image that is
 * now in that slot (its esp_partition_get_sha256 digest). Returns false on any failure. */
bool identity_store_hash(const esp_partition_t *target, const char *sha256_hex);
void identity_forget_hash(const esp_partition_t *target);

/* The running image is PENDING_VERIFY (first boot after an OTA, not yet confirmed). */
bool identity_ota_pending(void);

#ifdef __cplusplus
}
#endif
