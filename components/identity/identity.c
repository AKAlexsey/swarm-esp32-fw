#include "identity.h"

#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_mac.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sw_nvs.h"
#include "sw_otl.h"

/* Contract 5.6: when no hash is stored for the running slot (image flashed over USB) the firmware may report
 * esp_partition_get_sha256(running) ONLY if that equals `sha256sum firmware.bin`. For an IDF image with an
 * appended digest it does NOT (it is the appended digest = sha256 of the file minus its last 32 bytes), so the
 * default is to report "". Flip to 1 only if the hardware check proves equality. */
#ifndef IDENTITY_REPORT_PARTITION_SHA
#define IDENTITY_REPORT_PARTITION_SHA 0
#endif

_Static_assert(SW_NVS_ERR_NO_FREE_PAGES == ESP_ERR_NVS_NO_FREE_PAGES, "sw_nvs.h out of sync with nvs.h");
_Static_assert(SW_NVS_ERR_NEW_VERSION == ESP_ERR_NVS_NEW_VERSION_FOUND, "sw_nvs.h out of sync with nvs.h");

#define NS "swarm"
#define KEY_ID "id"
#define HASH_BLOB_LEN 64   /* [0..31] sha256 of the image file, [32..63] esp_partition_get_sha256 of the slot */

static bool s_nvs_ok;
static char s_id[17];
static uint8_t s_bind[32];     /* esp_partition_get_sha256(running) */
static bool s_bind_ok;
static char s_sha[65];         /* cached hash reported for the running image, "" when unknown */

static void hex_of(const uint8_t *in, size_t n, char *out)
{
    for (size_t i = 0; i < n; i++) {
        sprintf(out + 2 * i, "%02x", in[i]);
    }
}

static bool hex_to_bytes(const char *hex, uint8_t *out, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        unsigned v;
        if (sscanf(hex + 2 * i, "%2x", &v) != 1) {
            return false;
        }
        out[i] = (uint8_t)v;
    }
    return true;
}

/* NVS keys are limited to 15 chars ("h_ota_0"). Returns false for a label that would not fit. */
#define KEY_BUF 24
static bool hash_key(const esp_partition_t *p, char *key)
{
    int n = snprintf(key, KEY_BUF, "h_%s", p->label);
    return n > 0 && n <= 15;
}

/* Only ever called for the RUNNING partition when reading (see identity_init). */
static void load_running_hash(const esp_partition_t *running)
{
    s_sha[0] = '\0';
    s_bind_ok = esp_partition_get_sha256(running, s_bind) == ESP_OK;
    if (s_nvs_ok && s_bind_ok) {
        nvs_handle_t h;
        if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
            char key[KEY_BUF];
            uint8_t blob[HASH_BLOB_LEN];
            size_t len = sizeof blob;
            if (hash_key(running, key) && nvs_get_blob(h, key, blob, &len) == ESP_OK && len == sizeof blob &&
                memcmp(blob + 32, s_bind, 32) == 0) {          /* stale if a later USB flash replaced the slot */
                hex_of(blob, 32, s_sha);
            }
            nvs_close(h);
        }
    }
#if IDENTITY_REPORT_PARTITION_SHA
    if (!s_sha[0] && s_bind_ok) {
        hex_of(s_bind, 32, s_sha);
    }
#endif
}

void identity_init(void)
{
    esp_err_t e = nvs_flash_init();
    if (sw_nvs_wipe_allowed(e)) {
        /* blank/truncated or newer-format NVS: wipe once and retry. Any OTHER error leaves the partition alone (the
         * stored id may still be readable after a transient fault) and the firmware runs without persistence:
         * id "" and set_id -> error/storage. */
        if (nvs_flash_erase() == ESP_OK) {
            e = nvs_flash_init();
        }
    }
    s_nvs_ok = (e == ESP_OK);

    s_id[0] = '\0';
    if (s_nvs_ok) {
        nvs_handle_t h;
        if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
            char tmp[sizeof s_id];
            size_t len = sizeof tmp;
            if (nvs_get_str(h, KEY_ID, tmp, &len) == ESP_OK && sw_id_valid(tmp)) {
                strcpy(s_id, tmp);
            }
            nvs_close(h);
        }
    }
    load_running_hash(esp_ota_get_running_partition());
}

bool identity_ota_pending(void)
{
    esp_ota_img_states_t st;
    const esp_partition_t *running = esp_ota_get_running_partition();
    return running && esp_ota_get_state_partition(running, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
}

static const char *reset_name(void)
{
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "ext";
    case ESP_RST_SW: return "sw";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "sdio";
    default: return "unknown";
    }
}

void identity_fill(sw_ident_t *out)
{
    memset(out, 0, sizeof *out);
    const esp_app_desc_t *d = esp_app_get_description();
    snprintf(out->fw, sizeof out->fw, "%s", d->version);
    snprintf(out->sha256, sizeof out->sha256, "%s", s_sha);
    snprintf(out->id, sizeof out->id, "%s", s_id);

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(out->mac, sizeof out->mac, "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    const esp_partition_t *running = esp_ota_get_running_partition();
    snprintf(out->partition, sizeof out->partition, "%s", running ? running->label : "");
    out->ota_pending = identity_ota_pending();
    snprintf(out->reset, sizeof out->reset, "%s", reset_name());
}

bool identity_set_id(const char *id)
{
    if (!s_nvs_ok || !sw_id_valid(id)) {
        return false;
    }
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    bool ok = nvs_set_str(h, KEY_ID, id) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) {
        strcpy(s_id, id);
    }
    return ok;
}

bool identity_store_hash(const esp_partition_t *target, const char *sha256_hex)
{
    uint8_t blob[HASH_BLOB_LEN];
    if (!s_nvs_ok || !target || !sw_otl_is_hex64(sha256_hex) || !hex_to_bytes(sha256_hex, blob, 32)) {
        return false;
    }
    if (esp_partition_get_sha256(target, blob + 32) != ESP_OK) {   /* also re-verifies the written image */
        return false;
    }
    char key[KEY_BUF];
    if (!hash_key(target, key)) {
        return false;
    }
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    bool ok = nvs_set_blob(h, key, blob, sizeof blob) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

void identity_forget_hash(const esp_partition_t *target)
{
    nvs_handle_t h;
    char key[KEY_BUF];
    if (!s_nvs_ok || !target || !hash_key(target, key) || nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_erase_key(h, key);
    nvs_commit(h);
    nvs_close(h);
}
