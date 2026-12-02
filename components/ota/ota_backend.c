#include "ota_backend.h"

#include <stdio.h>
#include <string.h>

#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "identity.h"
#include "mbedtls/sha256.h"

static esp_ota_handle_t s_handle;
static const esp_partition_t *s_target;
static bool s_open;
static esp_timer_handle_t s_deadline;     /* NULL: no timer (image was not pending at boot) */
static SemaphoreHandle_t s_lock;          /* serialises ota_be_confirm against deadline_cb */
static int64_t s_deadline_at_us;          /* esp_timer_get_time() (boot-relative) at which rollback fires */
static mbedtls_sha256_context s_sha;
static bool s_sha_live;                   /* s_sha was started and not yet freed */

/* Rolls back to the previous image and reboots. Returns only if rollback is impossible (no previous image):
 * then the unconfirmed image simply keeps running. */
static void rollback_now(void)
{
    esp_ota_mark_app_invalid_rollback_and_reboot();
}

/* Blocks until the lock is ours (portMAX_DELAY never times out); false only if the take itself failed. */
static bool lock(void)
{
    return !s_lock || xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE;
}

static void unlock(void)
{
    if (s_lock) {
        xSemaphoreGive(s_lock);
    }
}

/* Start the one-shot timer for the time left until s_deadline_at_us (at least 1 ms: an overdue deadline fires
 * at once). */
static bool arm_remaining(void)
{
    int64_t left_us = s_deadline_at_us - esp_timer_get_time();
    if (left_us < 1000) {
        left_us = 1000;
    }
    return s_deadline && esp_timer_start_once(s_deadline, (uint64_t)left_us) == ESP_OK;
}

static void deadline_cb(void *arg)
{
    (void)arg;
    /* Runs on the esp_timer task: independent of the link task, so a wedged UART loop cannot block it.
     * esp_ota_mark_app_invalid_rollback() acts on the ACTIVE otadata entry whatever its state, so a confirmed
     * image must never reach it: take the lock (a confirm in progress finishes first) and re-check that the
     * image is still pending. */
    if (!lock()) {
        return;
    }
    if (identity_ota_pending()) {
        rollback_now();                       /* does not return when a previous image exists */
    }
    unlock();
}

void ota_backend_init(void)
{
    if (!identity_ota_pending()) {
        return;
    }
    s_lock = xSemaphoreCreateMutex();
    const esp_timer_create_args_t args = { .callback = deadline_cb, .name = "ota_deadline" };
    s_deadline_at_us = (int64_t)OTA_CONFIRM_DEADLINE_MS * 1000;          /* esp_timer time starts at boot */
    if (!s_lock || esp_timer_create(&args, &s_deadline) != ESP_OK) {
        s_deadline = NULL;
        rollback_now();                       /* never run an unconfirmed image without a deadline */
        return;
    }
    if (!arm_remaining()) {
        rollback_now();
    }
}

/* Release the SHA-256 context. Safe to call at any time, any number of times: on the ESP32 an abandoned context
 * can keep the hardware SHA engine claimed. */
static void sha_release(void)
{
    if (s_sha_live) {
        mbedtls_sha256_free(&s_sha);
        s_sha_live = false;
    }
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
    sha_release();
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
    sha_release();
}

bool ota_be_commit(const char *sha256_hex)
{
    if (!s_open) {
        return false;
    }
    s_open = false;                                   /* esp_ota_end releases the handle in every case */
    sha_release();                                    /* the digest is final; never keep the engine claimed */
    if (esp_ota_end(s_handle) != ESP_OK) {
        return false;                                 /* image failed validation: nothing was changed */
    }
    /* Store the hash BEFORE switching the boot partition, so a storage failure cannot leave a half-done state. */
    if (!identity_store_hash(s_target, sha256_hex)) {
        return false;
    }
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (esp_ota_set_boot_partition(s_target) != ESP_OK || esp_ota_get_boot_partition() != s_target) {
        if (running && esp_ota_set_boot_partition(running) == ESP_OK) {
            /* With rollback enabled set_boot_partition() writes state NEW: the good image we are running would
             * become PENDING_VERIFY at the next boot. Mark it valid again so the revert leaves no trace. */
            esp_ota_mark_app_valid_cancel_rollback();
        }
        identity_forget_hash(s_target);
        return false;
    }
    return true;
}

bool ota_be_confirm(void)
{
    (void)lock();
    /* Stop the deadline FIRST: marking valid takes a flash write, and a timer that fires after the image is valid
     * would roll a confirmed image back. */
    if (s_deadline) {
        esp_timer_stop(s_deadline);
    }
    if (esp_ota_mark_app_valid_cancel_rollback() != ESP_OK) {
        /* still unconfirmed: put the deadline back (the remaining time, or at once when it is already over) */
        if (s_deadline && !arm_remaining()) {
            rollback_now();
        }
        unlock();
        return false;
    }
    unlock();
    return true;
}

void ota_be_sha_start(void)
{
    sha_release();
    mbedtls_sha256_init(&s_sha);
    mbedtls_sha256_starts(&s_sha, 0);
    s_sha_live = true;
}

void ota_be_sha_update(const uint8_t *data, size_t n)
{
    if (s_sha_live) {
        mbedtls_sha256_update(&s_sha, data, n);
    }
}

void ota_be_sha_finish_hex(char out[65])
{
    uint8_t d[32] = {0};
    if (s_sha_live) {
        mbedtls_sha256_finish(&s_sha, d);
    }
    sha_release();
    for (int i = 0; i < 32; i++) {
        sprintf(out + 2 * i, "%02x", d[i]);
    }
}
