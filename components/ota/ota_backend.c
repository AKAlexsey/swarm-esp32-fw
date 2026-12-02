#include "ota_backend.h"

#include <stdio.h>
#include <string.h>

#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "identity.h"
#include "mbedtls/sha256.h"

static esp_ota_handle_t s_handle;
static const esp_partition_t *s_target;
static bool s_open;
static esp_timer_handle_t s_deadline;
static mbedtls_sha256_context s_sha;

static void deadline_cb(void *arg)
{
    (void)arg;
    /* Runs on the esp_timer task: independent of the link task, so a wedged UART loop cannot block it.
     * Does not return when a previous image exists (bootloader rolls back). If rollback is impossible the
     * call returns and we simply keep running the unconfirmed image. */
    esp_ota_mark_app_invalid_rollback_and_reboot();
}

void ota_backend_init(void)
{
    if (!identity_ota_pending()) {
        return;
    }
    const esp_timer_create_args_t args = { .callback = deadline_cb, .name = "ota_deadline" };
    if (esp_timer_create(&args, &s_deadline) != ESP_OK) {
        return;
    }
    int64_t elapsed_us = esp_timer_get_time();                 /* time since boot */
    int64_t left_us = (int64_t)OTA_CONFIRM_DEADLINE_MS * 1000 - elapsed_us;
    if (left_us < 1000) {
        left_us = 1000;
    }
    esp_timer_start_once(s_deadline, (uint64_t)left_us);
}

bool ota_be_pending(void)
{
    return identity_ota_pending();
}

uint32_t ota_be_part_size(void)
{
    const esp_partition_t *p = esp_ota_get_next_update_partition(NULL);
    return p ? p->size : 0;
}

bool ota_be_begin(uint32_t size)
{
    if (s_open) {
        esp_ota_abort(s_handle);
        s_open = false;
    }
    s_target = esp_ota_get_next_update_partition(NULL);
    if (!s_target || size == 0 || size > s_target->size) {
        return false;
    }
    if (esp_ota_begin(s_target, OTA_WITH_SEQUENTIAL_WRITES, &s_handle) != ESP_OK) {
        return false;
    }
    s_open = true;
    return true;
}

bool ota_be_write(const uint8_t *data, size_t n)
{
    return s_open && esp_ota_write(s_handle, data, n) == ESP_OK;
}

void ota_be_abort(void)
{
    if (s_open) {
        esp_ota_abort(s_handle);
        s_open = false;
    }
}

bool ota_be_commit(const char *sha256_hex)
{
    if (!s_open) {
        return false;
    }
    s_open = false;                                   /* esp_ota_end releases the handle in every case */
    if (esp_ota_end(s_handle) != ESP_OK) {
        return false;                                 /* image failed validation: nothing was changed */
    }
    /* Store the hash BEFORE switching the boot partition, so a storage failure cannot leave a half-done state. */
    if (!identity_store_hash(s_target, sha256_hex)) {
        return false;
    }
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (esp_ota_set_boot_partition(s_target) != ESP_OK || esp_ota_get_boot_partition() != s_target) {
        if (running) {
            esp_ota_set_boot_partition(running);      /* revert */
        }
        identity_forget_hash(s_target);
        return false;
    }
    return true;
}

bool ota_be_confirm(void)
{
    if (esp_ota_mark_app_valid_cancel_rollback() != ESP_OK) {
        return false;
    }
    if (s_deadline) {
        esp_timer_stop(s_deadline);
    }
    return true;
}

void ota_be_sha_start(void)
{
    mbedtls_sha256_init(&s_sha);
    mbedtls_sha256_starts(&s_sha, 0);
}

void ota_be_sha_update(const uint8_t *data, size_t n)
{
    mbedtls_sha256_update(&s_sha, data, n);
}

void ota_be_sha_finish_hex(char out[65])
{
    uint8_t d[32];
    mbedtls_sha256_finish(&s_sha, d);
    mbedtls_sha256_free(&s_sha);
    for (int i = 0; i < 32; i++) {
        sprintf(out + 2 * i, "%02x", d[i]);
    }
}
