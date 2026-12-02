/* components/ota/ota_backend.c compiled on the host against fake ESP-IDF headers (test/stubs) and fake esp_ota_*,
 * esp_timer, mutex and mbedTLS functions defined here. Checks the confirm/deadline ordering and race, the revert
 * path of ota_be_commit and the SHA context lifecycle. No flash, no timing: the "timer" fires when the test says so. */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_ota_ops.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "identity.h"
#include "mbedtls/sha256.h"
#include "ota_backend.h"
#include "t.h"

#define LOGMAX 2048

static struct {
    char log[LOGMAX];                 /* ordered call log: "stop;mark_valid;..." */
    /* flash model */
    bool pending;                     /* identity_ota_pending() */
    esp_err_t mark_valid_rc;
    bool mark_valid_sets_valid;       /* a successful mark_valid clears `pending` */
    esp_err_t set_boot_rc_target, set_boot_rc_running;
    bool set_boot_noop;               /* set_boot_partition(target) says OK but the boot partition does not change */
    const esp_partition_t *boot;      /* esp_ota_get_boot_partition() */
    esp_err_t end_rc;
    bool store_ok;
    int  rollbacks;                   /* esp_ota_mark_app_invalid_rollback_and_reboot calls */
    int  forgets;
    /* timer model */
    esp_timer_cb_t cb;
    bool timer_created, timer_running;
    uint64_t timer_us;
    esp_err_t create_rc, start_rc;
    int64_t now_us;
    /* mutex model */
    bool held;
    int  blocked;                     /* Take() while held: the real call would block, here it reports "blocked" */
    void (*in_mark_valid)(void);      /* hook: runs inside esp_ota_mark_app_valid_cancel_rollback */
    /* sha model */
    int  sha_frees, sha_live;
} M;

static esp_partition_t P0 = { "ota_0", 0x1F0000 }, P1 = { "ota_1", 0x1F0000 };

static void ev(const char *s)
{
    size_t l = strlen(M.log);
    snprintf(M.log + l, LOGMAX - l, "%s;", s);
}

static void reset(void)
{
    memset(&M, 0, sizeof M);
    M.store_ok = true;
    M.boot = &P0;
    M.mark_valid_sets_valid = true;
}

/* ---- fakes: esp_ota_* */
const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *s) { (void)s; return &P1; }
const esp_partition_t *esp_ota_get_running_partition(void) { return &P0; }
const esp_partition_t *esp_ota_get_boot_partition(void) { return M.boot; }
esp_err_t esp_ota_begin(const esp_partition_t *p, size_t n, esp_ota_handle_t *h) { (void)p; (void)n; *h = 7; ev("begin"); return ESP_OK; }
esp_err_t esp_ota_write(esp_ota_handle_t h, const void *d, size_t n) { (void)h; (void)d; (void)n; return ESP_OK; }
esp_err_t esp_ota_end(esp_ota_handle_t h) { (void)h; ev("end"); return M.end_rc; }
esp_err_t esp_ota_abort(esp_ota_handle_t h) { (void)h; ev("abort"); return ESP_OK; }
esp_err_t esp_ota_set_boot_partition(const esp_partition_t *p)
{
    if (p == &P1) {
        ev("set_boot_target");
        if (M.set_boot_rc_target == ESP_OK && !M.set_boot_noop) M.boot = p;
        return M.set_boot_rc_target;
    }
    ev("set_boot_running");
    if (M.set_boot_rc_running == ESP_OK) M.boot = p;
    return M.set_boot_rc_running;
}
esp_err_t esp_ota_mark_app_valid_cancel_rollback(void)
{
    ev("mark_valid");
    if (M.in_mark_valid) M.in_mark_valid();
    if (M.mark_valid_rc == ESP_OK && M.mark_valid_sets_valid) M.pending = false;
    return M.mark_valid_rc;
}
esp_err_t esp_ota_mark_app_invalid_rollback_and_reboot(void) { ev("rollback"); M.rollbacks++; return ESP_OK; }

/* ---- fakes: identity */
bool identity_ota_pending(void) { return M.pending; }
bool identity_store_hash(const esp_partition_t *t, const char *h) { (void)t; (void)h; ev("store_hash"); return M.store_ok; }
void identity_forget_hash(const esp_partition_t *t) { (void)t; ev("forget_hash"); M.forgets++; }

/* ---- fakes: timer */
esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *out)
{
    if (M.create_rc != ESP_OK) return M.create_rc;
    M.cb = a->callback;
    M.timer_created = true;
    *out = (esp_timer_handle_t)&M;
    return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t us)
{
    (void)t;
    if (M.start_rc != ESP_OK) return M.start_rc;
    M.timer_running = true;
    M.timer_us = us;
    ev("start");
    return ESP_OK;
}
esp_err_t esp_timer_stop(esp_timer_handle_t t) { (void)t; ev("stop"); M.timer_running = false; return ESP_OK; }
int64_t esp_timer_get_time(void) { return M.now_us; }

/* ---- fakes: mutex (single-threaded model: Take on a held mutex = "would block") */
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (SemaphoreHandle_t)&M.held; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t t)
{
    (void)s; (void)t;
    if (M.held) { M.blocked++; return pdFALSE; }
    M.held = true;
    return pdTRUE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t s) { (void)s; M.held = false; return pdTRUE; }

/* ---- fakes: mbedTLS */
void mbedtls_sha256_init(mbedtls_sha256_context *c) { c->live = 0; }
int mbedtls_sha256_starts(mbedtls_sha256_context *c, int is224) { (void)is224; c->live = 1; M.sha_live++; return 0; }
int mbedtls_sha256_update(mbedtls_sha256_context *c, const unsigned char *in, size_t n) { (void)in; (void)n; CHECK(c->live == 1); return 0; }
int mbedtls_sha256_finish(mbedtls_sha256_context *c, unsigned char out[32]) { CHECK(c->live == 1); memset(out, 0xab, 32); return 0; }
void mbedtls_sha256_free(mbedtls_sha256_context *c) { M.sha_frees++; if (c->live) M.sha_live--; c->live = 0; }

/* ======================================================================================== */

static void init_pending(int64_t boot_elapsed_us)
{
    reset();
    M.pending = true;
    M.now_us = boot_elapsed_us;
    ota_backend_init();
}

static void init_tests(void)
{
    reset();
    ota_backend_init();                                      /* valid image: nothing is armed */
    CHECK_STR(M.log, "");
    CHECK(!M.timer_created);

    init_pending(2 * 1000000);                               /* pending, 2 s after boot: 28 s left */
    CHECK(M.timer_running);
    CHECK_INT(M.timer_us, 28 * 1000000);
    CHECK_INT(M.rollbacks, 0);

    init_pending(31 * 1000000);                              /* already overdue: fire at once (1 ms) */
    CHECK(M.timer_running);
    CHECK_INT(M.timer_us, 1000);

    /* no deadline can be set up: do not run unconfirmed without one, ask for the rollback right away */
    reset(); M.pending = true; M.create_rc = ESP_FAIL;
    ota_backend_init();
    CHECK_INT(M.rollbacks, 1);
    CHECK(!M.timer_running);

    reset(); M.pending = true; M.start_rc = ESP_FAIL;
    ota_backend_init();
    CHECK_INT(M.rollbacks, 1);
}

static void deadline_tests(void)
{
    init_pending(1 * 1000000);
    M.log[0] = 0;
    M.cb(NULL);                                              /* deadline fires while still pending */
    CHECK_INT(M.rollbacks, 1);

    init_pending(1 * 1000000);
    M.pending = false;                                       /* confirmed by some other path: callback must not roll back */
    M.cb(NULL);
    CHECK_INT(M.rollbacks, 0);
    CHECK(!M.held);                                          /* and does not keep the lock */
}

static void confirm_tests(void)
{
    /* order: the timer is stopped BEFORE the image is marked valid */
    init_pending(1 * 1000000);
    M.log[0] = 0;
    CHECK(ota_be_confirm());
    CHECK_STR(M.log, "stop;mark_valid;");
    CHECK(!M.timer_running);
    CHECK(!M.pending);
    M.cb(NULL);                                              /* a stray late callback finds a valid image */
    CHECK_INT(M.rollbacks, 0);

    /* mark_valid fails with time left: deadline is re-armed with the REMAINING time, not 30 s */
    init_pending(10 * 1000000);
    M.now_us = 12 * 1000000;
    M.mark_valid_rc = ESP_FAIL;
    M.log[0] = 0;
    CHECK(!ota_be_confirm());
    CHECK_STR(M.log, "stop;mark_valid;start;");
    CHECK(M.timer_running);
    CHECK_INT(M.timer_us, 18 * 1000000);
    CHECK(M.pending);
    CHECK(!M.held);
    /* ... and a retry that works stops it again */
    M.mark_valid_rc = ESP_OK;
    CHECK(ota_be_confirm());
    CHECK(!M.timer_running);

    /* mark_valid fails when the deadline is already over: fires at once */
    init_pending(1 * 1000000);
    M.now_us = 40 * 1000000;
    M.mark_valid_rc = ESP_FAIL;
    CHECK(!ota_be_confirm());
    CHECK(M.timer_running);
    CHECK_INT(M.timer_us, 1000);

    /* mark_valid fails and the timer cannot be re-armed: roll back instead of running without a deadline */
    init_pending(1 * 1000000);
    M.mark_valid_rc = ESP_FAIL;
    M.start_rc = ESP_FAIL;
    CHECK(!ota_be_confirm());
    CHECK_INT(M.rollbacks, 1);
}

/* the deadline fires on the timer task WHILE confirm is inside the (slow) flash write */
static void concurrent_deadline(void)
{
    M.cb(NULL);
}

static void race_tests(void)
{
    init_pending(29 * 1000000 + 999000);
    M.in_mark_valid = concurrent_deadline;
    CHECK(ota_be_confirm());
    CHECK_INT(M.blocked, 1);                                 /* the callback had to wait for the lock ... */
    CHECK_INT(M.rollbacks, 0);                               /* ... it did not roll back in the meantime */
    M.in_mark_valid = NULL;
    M.cb(NULL);                                              /* ... and once it gets the lock the image is valid */
    CHECK_INT(M.rollbacks, 0);
    CHECK(!M.held);
}

static void commit_tests(void)
{
    /* success */
    reset();
    CHECK(ota_be_begin(1000));
    ota_be_sha_start();
    M.log[0] = 0;
    CHECK(ota_be_commit("00"));
    CHECK_STR(M.log, "end;store_hash;set_boot_target;");
    CHECK(M.boot == &P1);

    /* esp_ota_end rejects the image */
    reset(); M.end_rc = ESP_FAIL;
    CHECK(ota_be_begin(1000));
    M.log[0] = 0;
    CHECK(!ota_be_commit("00"));
    CHECK_STR(M.log, "end;");

    /* NVS cannot store the hash: boot partition untouched, nothing to revert */
    reset(); M.store_ok = false;
    CHECK(ota_be_begin(1000));
    M.log[0] = 0;
    CHECK(!ota_be_commit("00"));
    CHECK_STR(M.log, "end;store_hash;");
    CHECK(M.boot == &P0);

    /* set_boot_partition(target) fails: revert to the running slot, then mark it valid again (revert wrote NEW) */
    reset(); M.set_boot_rc_target = ESP_FAIL;
    CHECK(ota_be_begin(1000));
    M.log[0] = 0;
    CHECK(!ota_be_commit("00"));
    CHECK_STR(M.log, "end;store_hash;set_boot_target;set_boot_running;mark_valid;forget_hash;");
    CHECK(M.boot == &P0);
    CHECK_INT(M.forgets, 1);

    /* boot partition reads back wrong although set_boot_partition said ok: same revert */
    reset(); M.set_boot_noop = true;
    CHECK(ota_be_begin(1000));
    M.log[0] = 0;
    CHECK(!ota_be_commit("00"));
    CHECK_STR(M.log, "end;store_hash;set_boot_target;set_boot_running;mark_valid;forget_hash;");
    CHECK(M.boot == &P0);

    /* revert itself fails: no mark_valid (nothing was rewritten), still reports failure */
    reset(); M.set_boot_rc_target = ESP_FAIL; M.set_boot_rc_running = ESP_FAIL;
    CHECK(ota_be_begin(1000));
    M.log[0] = 0;
    CHECK(!ota_be_commit("00"));
    CHECK_STR(M.log, "end;store_hash;set_boot_target;set_boot_running;forget_hash;");
}

static void sha_tests(void)
{
    /* abort mid-transfer frees the context, a second abort is harmless */
    reset();
    CHECK(ota_be_begin(1000));
    ota_be_sha_start();
    ota_be_sha_update((const uint8_t *)"abc", 3);
    CHECK_INT(M.sha_live, 1);
    ota_be_abort();
    CHECK_INT(M.sha_live, 0);
    CHECK_INT(M.sha_frees, 1);
    ota_be_abort();
    CHECK_INT(M.sha_frees, 1);                               /* not freed twice */

    /* finish frees; abort afterwards (sha mismatch -> ota_fail -> ota_abort) frees nothing more */
    reset();
    CHECK(ota_be_begin(1000));
    ota_be_sha_start();
    char hex[65];
    ota_be_sha_finish_hex(hex);
    CHECK_STR(hex, "abababababababababababababababababababababababababababababababab");
    CHECK_INT(M.sha_frees, 1);
    ota_be_abort();
    CHECK_INT(M.sha_frees, 1);
    CHECK_INT(M.sha_live, 0);

    /* a new begin while a context is still live (aborted OTA never reported) releases it first */
    reset();
    CHECK(ota_be_begin(1000));
    ota_be_sha_start();
    CHECK(ota_be_begin(1000));
    CHECK_INT(M.sha_live, 0);
    ota_be_sha_start();
    CHECK_INT(M.sha_live, 1);
    CHECK(ota_be_commit("00"));                              /* commit also leaves nothing live */
    CHECK_INT(M.sha_live, 0);

    /* finish without start (should never happen) reports a zero digest, never crashes */
    reset();
    ota_be_sha_finish_hex(hex);
    CHECK_STR(hex, "0000000000000000000000000000000000000000000000000000000000000000");
}

void test_ota_backend(void)
{
    init_tests();
    deadline_tests();
    confirm_tests();
    race_tests();
    commit_tests();
    sha_tests();
}
