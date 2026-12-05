#include "mesh_esp.h"

#include <string.h>

#include "esp_event.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sw_idslot.h"

static const uint8_t BCAST[SW_MAC_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* ------------------------------------------------------------------ queue items (static storage, below) */

typedef struct {
    int8_t   rssi;
    uint8_t  mac[SW_MAC_LEN];                 /* source */
    uint16_t len;                             /* min(frame length, SW_AIR_FRAME_MAX + 1): 251 = "too long" */
    uint8_t  data[SW_AIR_FRAME_MAX + 1];
} ev_item_t;

/* a send status: tiny, in its own queue so that no burst of received frames can ever push one out */
typedef struct {
    uint8_t  mac[SW_MAC_LEN];                 /* destination of the frame the radio reports on */
    bool     ok;
} txs_item_t;

typedef enum { CMD_SET_STATE = 1, CMD_SEND, CMD_BROADCAST, CMD_SET_RADIO } cmd_kind_t;

typedef struct {
    uint8_t  kind;
    uint8_t  chan, power;                     /* CMD_SET_RADIO */
    uint8_t  mac[SW_MAC_LEN];                 /* CMD_SEND */
    uint16_t len;
    uint8_t  data[SW_AIR_PAYLOAD_MAX];        /* id (NUL-terminated), state blob, or message payload */
} cmd_item_t;

/* ------------------------------------------------------------------ static state */

static sw_mesh_t           s_mesh;            /* owned by the mesh task once it runs */
static mesh_esp_hooks_t    s_hooks;
static sw_mesh_cfg_t       s_cfg;             /* mesh task only (after start) */
static volatile bool       s_running;
static volatile bool       s_start_done;      /* mesh_esp_start() has returned (either way) */

static StaticQueue_t       s_rxq_buf, s_txsq_buf, s_cmdq_buf;
static uint8_t             s_rxq_mem[MESH_ESP_RX_Q_DEPTH * sizeof(ev_item_t)];
static uint8_t             s_txsq_mem[MESH_ESP_TXS_Q_DEPTH * sizeof(txs_item_t)];
static uint8_t             s_cmdq_mem[MESH_ESP_CMD_Q_DEPTH * sizeof(cmd_item_t)];
static QueueHandle_t       s_rxq, s_txsq, s_cmdq;

static StaticTask_t        s_tcb;
static StackType_t         s_stack[MESH_ESP_TASK_STACK];
static TaskHandle_t volatile s_task;          /* written once by the starter; the Wi-Fi callbacks only read it to wake the task */

static portMUX_TYPE        s_mux = portMUX_INITIALIZER_UNLOCKED;
/* The drone id on its way to the engine (F3c 1). NOT a command: it works whether or not the mesh is running yet and is never dropped
 * because a queue is full. put() by any task, take() by the mesh task on every loop, both under s_mux. */
static sw_idslot_t         s_idslot;
static mesh_esp_stats_t    s_st;
static mesh_esp_radio_t    s_radio;
static mesh_esp_snapshot_t s_snap;

/* The single place where the engine's unit meets the driver's. sw_mesh_cfg_t.tx_power_dbm is in dBm (contract 8.1);
 * esp_wifi_set_max_tx_power takes 0.25 dBm units, so x4 (2..20 dBm -> 8..80, inside the driver's 8..84).
 * The driver quantises the value, and not like the IDF header table (measured, IDF 5.5.3: 8..12 -> 2, 16..20 -> 14, 24 -> 22,
 * 28..36 -> 28, ..., 72..84 -> 72 quarter dBm; README "ESP32 glue"): read it back, do not assume. */
static int8_t tx_power_units(const sw_mesh_cfg_t *c)
{
    return (int8_t)(c->tx_power_dbm * 4);
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ------------------------------------------------------------------ ESP-NOW peers (mesh task / start only) */

static bool peer_ensure(const uint8_t mac[SW_MAC_LEN], bool lazy)
{
    if (esp_now_is_peer_exist(mac)) {
        return true;
    }
    esp_now_peer_info_t p;
    memset(&p, 0, sizeof p);
    memcpy(p.peer_addr, mac, SW_MAC_LEN);
    p.channel = 0;                            /* 0 = the current channel, so set_radio needs no peer update */
    p.ifidx = WIFI_IF_STA;
    p.encrypt = false;
    esp_err_t e = esp_now_add_peer(&p);
    if (e == ESP_OK) {
        s_st.peer_add++;
        if (lazy) {
            s_st.peer_add_lazy++;
        }
        return true;
    }
    s_st.peer_add_fail++;                     /* ESP_ERR_ESPNOW_FULL included: a counted error, never a crash */
    if (e == ESP_ERR_ESPNOW_FULL) {
        s_st.peer_full++;
    }
    s_st.last_send_err = e;
    return false;
}

static void peer_drop(const uint8_t mac[SW_MAC_LEN])
{
    if (esp_now_is_peer_exist(mac) && esp_now_del_peer(mac) == ESP_OK) {
        s_st.peer_del++;
    }
}

/* ------------------------------------------------------------------ engine HAL (mesh task) */

static bool h_radio_send(void *c, const uint8_t *dst, const uint8_t *buf, size_t len)
{
    (void)c;
    const uint8_t *to = dst != NULL ? dst : BCAST;
    if (dst != NULL && !peer_ensure(dst, true)) {      /* normally added on join; this covers a join whose add failed */
        s_st.radio_send_fail++;
        return false;
    }
    esp_err_t e = esp_now_send(to, buf, len);
    if (e != ESP_OK) {
        s_st.radio_send_fail++;
        s_st.last_send_err = e;
        return false;
    }
    s_st.radio_send_ok++;
    return true;
}

static uint32_t h_now(void *c)
{
    (void)c;
    return now_ms();
}

static void h_own_mac(void *c, uint8_t out[SW_MAC_LEN])
{
    (void)c;
    esp_read_mac(out, ESP_MAC_WIFI_STA);
}

static const sw_mesh_hal_t k_hal = {h_radio_send, h_now, h_own_mac};

/* ------------------------------------------------------------------ engine events: bookkeeping, count, forward */

static void s_join(void *c, const sw_peer_t *p)
{
    (void)c;
    peer_ensure(p->mac, false);
    s_st.ev_join++;
    if (s_hooks.sink != NULL && s_hooks.sink->on_peer_join != NULL) {
        s_hooks.sink->on_peer_join(s_hooks.sink_ctx, p);
    }
}

static void s_leave(void *c, const sw_peer_t *p)
{
    (void)c;
    peer_drop(p->mac);
    s_st.ev_leave++;
    if (s_hooks.sink != NULL && s_hooks.sink->on_peer_leave != NULL) {
        s_hooks.sink->on_peer_leave(s_hooks.sink_ctx, p);
    }
}

static void s_id(void *c, const sw_peer_t *p, const char *old)
{
    (void)c;
    s_st.ev_id++;
    if (s_hooks.sink != NULL && s_hooks.sink->on_peer_id != NULL) {
        s_hooks.sink->on_peer_id(s_hooks.sink_ctx, p, old);
    }
}

static void s_msg(void *c, const uint8_t src[SW_MAC_LEN], bool uni, uint16_t seq, const uint8_t *pl, size_t len, int8_t rssi)
{
    (void)c;
    s_st.ev_msg++;
    if (s_hooks.sink != NULL && s_hooks.sink->on_msg != NULL) {
        s_hooks.sink->on_msg(s_hooks.sink_ctx, src, uni, seq, pl, len, rssi);
    }
}

static void s_state(void *c, const uint8_t src[SW_MAC_LEN], uint16_t age, const uint8_t *blob, size_t len, int8_t rssi)
{
    (void)c;
    s_st.ev_state++;
    if (s_hooks.sink != NULL && s_hooks.sink->on_state != NULL) {
        s_hooks.sink->on_state(s_hooks.sink_ctx, src, age, blob, len, rssi);
    }
}

static void s_dup(void *c, const uint8_t src[SW_MAC_LEN], const char *id)
{
    (void)c;
    s_st.ev_dup++;
    if (s_hooks.sink != NULL && s_hooks.sink->on_dup_id != NULL) {
        s_hooks.sink->on_dup_id(s_hooks.sink_ctx, src, id);
    }
}

static void s_sent(void *c, uint16_t seq, bool uni, bool ok, sw_sent_reason_t reason)
{
    (void)c;
    if (s_hooks.sink != NULL && s_hooks.sink->on_sent != NULL) {
        s_hooks.sink->on_sent(s_hooks.sink_ctx, seq, uni, ok, reason);
    }
}
static const sw_mesh_sink_t k_sink = {s_join, s_leave, s_id, s_msg, s_state, s_dup, s_sent};

/* ------------------------------------------------------------------ Wi-Fi task callbacks: copy, enqueue, return */

/* The mesh task sleeps on its notification (not on one queue), so a frame and a status wake it equally. Before the task exists
 * nothing is lost: the queues hold the items and the task's first loop drains them. */
static void wake_mesh_task(void)
{
    TaskHandle_t t = s_task;
    if (t != NULL) {
        xTaskNotifyGive(t);
    }
}

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    s_st.rx_cb++;
    if (info == NULL || info->src_addr == NULL || len < 0 || (len > 0 && data == NULL)) {
        return;
    }
    static ev_item_t it;                       /* the Wi-Fi task is the only caller: one static item, not 270 B of its stack */
    it.rssi = info->rx_ctrl != NULL ? (int8_t)info->rx_ctrl->rssi : -127;
    memcpy(it.mac, info->src_addr, SW_MAC_LEN);
    it.len = (uint16_t)(len > SW_AIR_FRAME_MAX ? SW_AIR_FRAME_MAX + 1 : len);   /* the engine counts > 250 as bad_len */
    if (it.len > 0) {
        memcpy(it.data, data, it.len);
    }
    if (xQueueSend(s_rxq, &it, 0) != pdTRUE) {
        s_st.rx_q_drops++;
    }
    wake_mesh_task();
}

static void on_sent(const esp_now_send_info_t *tx, esp_now_send_status_t status)
{
    s_st.txs_cb++;
    if (tx == NULL || tx->des_addr == NULL) {
        return;
    }
    txs_item_t it;                             /* 8 bytes: on the stack, and its own queue (see mesh_esp.h) */
    it.ok = status == ESP_NOW_SEND_SUCCESS;
    memcpy(it.mac, tx->des_addr, SW_MAC_LEN);
    if (xQueueSend(s_txsq, &it, 0) != pdTRUE) {
        s_st.txs_q_drops++;                    /* cannot happen (depth >= SW_CFG_PENDING_MAX); the engine would recover after SW_CFG_STATUS_LOST_MS */
    }
    wake_mesh_task();
}

/* ------------------------------------------------------------------ radio */

static void radio_readback(void)
{
    mesh_esp_radio_t r;
    memset(&r, 0, sizeof r);
    wifi_second_chan_t second;
    wifi_country_t cc;
    int8_t pw = 0;
    r.up = true;
    if (esp_wifi_get_channel(&r.channel, &second) != ESP_OK) {
        r.channel = 0;
    }
    if (esp_wifi_get_max_tx_power(&pw) == ESP_OK) {
        r.tx_power = pw;
    }
    if (esp_wifi_get_country(&cc) == ESP_OK) {
        memcpy(r.country, cc.cc, 2);
        r.schan = cc.schan;
        r.nchan = cc.nchan;
    }
    portENTER_CRITICAL(&s_mux);
    s_radio = r;
    portEXIT_CRITICAL(&s_mux);
}

/* channel + power from the config; the country must already be set */
static esp_err_t radio_apply(const sw_mesh_cfg_t *c)
{
    esp_err_t e = esp_wifi_set_channel(c->channel, WIFI_SECOND_CHAN_NONE);
    if (e != ESP_OK) {
        return e;
    }
    e = esp_wifi_set_max_tx_power(tx_power_units(c));
    radio_readback();
    return e;
}

static esp_err_t radio_bring_up(const mesh_esp_config_t *c)
{
    esp_err_t e;
    /* netif + the default event loop: esp_wifi_init posts its events there. No netif is created: nothing will ever
     * get an IP address, and ESP-NOW does not need one. */
    if ((e = esp_netif_init()) != ESP_OK) {
        return e;
    }
    e = esp_event_loop_create_default();
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {      /* INVALID_STATE: someone created it already */
        return e;
    }
    wifi_init_config_t wic = WIFI_INIT_CONFIG_DEFAULT();
    if ((e = esp_wifi_init(&wic)) != ESP_OK) {
        return e;
    }
    if ((e = esp_wifi_set_storage(WIFI_STORAGE_RAM)) != ESP_OK ||     /* never write Wi-Fi settings to NVS */
        (e = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK ||
        (e = esp_wifi_start()) != ESP_OK) {                          /* never connects to an AP */
        return e;
    }
    if ((e = esp_wifi_set_ps(WIFI_PS_NONE)) != ESP_OK) {              /* radio always on: no modem-sleep latency */
        return e;
    }
    /* Country first: the default "01" world setting allows channels 1..11 only; channel 13 needs a real country. */
    if ((e = esp_wifi_set_country_code(c->country, false)) != ESP_OK) {
        return e;
    }
    wifi_country_t cc;
    if ((e = esp_wifi_get_country(&cc)) != ESP_OK) {
        return e;
    }
    if (c->mesh.channel < cc.schan || c->mesh.channel > cc.schan + cc.nchan - 1) {
        return ESP_ERR_INVALID_ARG;                                   /* the country does not allow the channel */
    }
    if ((e = radio_apply(&c->mesh)) != ESP_OK) {
        return e;
    }
    if ((e = esp_now_init()) != ESP_OK) {
        return e;
    }
    if ((e = esp_now_register_recv_cb(on_recv)) != ESP_OK ||
        (e = esp_now_register_send_cb(on_sent)) != ESP_OK) {
        return e;
    }
    if (!peer_ensure(BCAST, false)) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------ mesh task */

static void do_cmd(const cmd_item_t *c)
{
    bool ok = true;
    switch (c->kind) {
    case CMD_SET_STATE:
        ok = sw_mesh_set_state(&s_mesh, c->data, c->len) == SW_MESH_OK;
        break;
    case CMD_SEND:
        ok = sw_mesh_send(&s_mesh, c->mac, c->data, c->len, NULL) == SW_MESH_OK;
        break;
    case CMD_BROADCAST:
        ok = sw_mesh_broadcast(&s_mesh, c->data, c->len, NULL) == SW_MESH_OK;
        break;
    case CMD_SET_RADIO: {
        sw_mesh_cfg_t n = s_cfg;
        if (c->chan != 0) {
            n.channel = c->chan;
        }
        if (c->power != 0) {
            n.tx_power_dbm = c->power;
        }
        ok = sw_mesh_cfg_validate(&n) == SW_CFG_OK && radio_apply(&n) == ESP_OK && sw_mesh_set_config(&s_mesh, &n);
        if (ok) {
            s_cfg = n;
        }
        break;
    }
    default:
        ok = false;
        break;
    }
    if (!ok) {
        s_st.cmd_failed++;
    }
}

static void mesh_task(void *arg)
{
    (void)arg;
    static ev_item_t ev;                       /* static: keeps ~270 B of queue items off the task stack */
    static cmd_item_t cmd;
    uint32_t last_tick = now_ms();
    uint32_t last_snap = 0;
    for (;;) {
        /* Wake on a frame or a send status (the callbacks notify this task), or when MESH_ESP_LOOP_MS have passed since the last
         * tick: commands are polled, so the cost of another wake source is traded for at most MESH_ESP_LOOP_MS of command latency.
         * The wait is the time LEFT of the period (not a fresh period after the loop's own work), so the gap between two ticks
         * stays <= MESH_ESP_LOOP_MS = SW_CFG_TICK_MS, which the `sent` deadline (sw_mesh_cfg.h) counts on. At least 1 ms, so a
         * slow loop never spins. The queues are drained whether or not a notification arrived. */
        uint32_t since = now_ms() - last_tick;
        uint32_t left = since >= MESH_ESP_LOOP_MS ? 1 : MESH_ESP_LOOP_MS - since;
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(left));
        /* the id first: whatever set_id stored while the radio was coming up (or while the command queue was full) is the id the engine
         * must announce from this very loop on, and the commands below (set_state needs an id) see it */
        char new_id[SW_ID_MAX + 1];
        portENTER_CRITICAL(&s_mux);
        bool have_id = sw_idslot_take(&s_idslot, new_id);
        portEXIT_CRITICAL(&s_mux);
        if (have_id && !sw_mesh_set_id(&s_mesh, new_id)) {
            s_st.cmd_failed++;                 /* cannot happen: put() validated it */
        }
        /* statuses first: they free destinations and complete `sent`; every one that was queued is delivered (the bound is
         * generous: statuses keep arriving while this runs) */
        txs_item_t ts;
        for (unsigned n = 0; n < 2 * MESH_ESP_TXS_Q_DEPTH && xQueueReceive(s_txsq, &ts, 0) == pdTRUE; n++) {
            sw_mesh_on_send_status(&s_mesh, ts.mac, ts.ok);
        }
        for (unsigned n = 0; n < 2 * MESH_ESP_RX_Q_DEPTH && xQueueReceive(s_rxq, &ev, 0) == pdTRUE; n++) {   /* bounded: new frames keep arriving */
            if (s_hooks.rx != NULL) {
                s_hooks.rx(s_hooks.drv_ctx, ev.mac, ev.rssi, ev.data, ev.len);
            } else {
                sw_mesh_on_radio_rx(&s_mesh, ev.mac, ev.rssi, ev.data, ev.len);
            }
        }
        for (unsigned n = 0; n < MESH_ESP_CMD_Q_DEPTH && xQueueReceive(s_cmdq, &cmd, 0) == pdTRUE; n++) {
            do_cmd(&cmd);
        }
        if (s_hooks.tick != NULL) {
            s_hooks.tick(s_hooks.drv_ctx, &s_mesh);
        } else {
            sw_mesh_tick(&s_mesh);
        }
        uint32_t t = now_ms();
        uint32_t gap = t - last_tick;
        last_tick = t;
        s_st.loops++;
        if (gap > s_st.loop_gap_ms_max) {
            s_st.loop_gap_ms_max = gap;
        }
        if (t - last_snap >= 50 || t < last_snap) {            /* 20 Hz is plenty for a status read */
            last_snap = t;
            portENTER_CRITICAL(&s_mux);
            s_snap.cnt = *sw_mesh_counters(&s_mesh);
            s_snap.peers = (uint8_t)sw_mesh_peer_active_count(&s_mesh);
            s_snap.time_synced = sw_mesh_time_synced(&s_mesh);
            portEXIT_CRITICAL(&s_mux);
        }
        if (s_hooks.on_cycle != NULL) {
            s_hooks.on_cycle(s_hooks.cycle_ctx, &s_mesh);
        }
    }
}

/* ------------------------------------------------------------------ public API */

void mesh_esp_config_default(mesh_esp_config_t *c)
{
    memset(c, 0, sizeof *c);
    sw_mesh_cfg_default(&c->mesh);
    strcpy(c->country, MESH_ESP_COUNTRY_DEF);
}

static esp_err_t mesh_esp_start_impl(const mesh_esp_config_t *c, const char *id)
{
    if (s_running || s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    mesh_esp_config_t def;
    if (c == NULL) {
        mesh_esp_config_default(&def);
        c = &def;
    }
    if (sw_mesh_cfg_validate(&c->mesh) != SW_CFG_OK || c->country[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    s_hooks = c->hooks;
    s_cfg = c->mesh;
    s_rxq = xQueueCreateStatic(MESH_ESP_RX_Q_DEPTH, sizeof(ev_item_t), s_rxq_mem, &s_rxq_buf);
    s_txsq = xQueueCreateStatic(MESH_ESP_TXS_Q_DEPTH, sizeof(txs_item_t), s_txsq_mem, &s_txsq_buf);
    s_cmdq = xQueueCreateStatic(MESH_ESP_CMD_Q_DEPTH, sizeof(cmd_item_t), s_cmdq_mem, &s_cmdq_buf);

    esp_err_t e = radio_bring_up(c);
    if (e == ESP_OK && !sw_mesh_init(&s_mesh, &c->mesh, &k_hal, NULL, &k_sink, NULL)) {
        e = ESP_FAIL;
    }
    if (e == ESP_OK) {
        if (id != NULL && id[0] != '\0') {
            sw_mesh_set_id(&s_mesh, id);       /* an id the engine rejects is left empty: the link layer validated it */
        }
        s_task = xTaskCreateStatic(mesh_task, "mesh", MESH_ESP_TASK_STACK, NULL, MESH_ESP_TASK_PRIO, s_stack, &s_tcb);
        if (s_task == NULL) {
            e = ESP_ERR_NO_MEM;
        }
    }
    if (e != ESP_OK) {
        s_st.last_send_err = e;                /* leave nothing half-started: the v1 firmware runs on without a mesh */
        esp_now_deinit();                      /* each call is harmless if its step never ran */
        esp_wifi_stop();
        esp_wifi_deinit();
        return e;
    }
    s_st.start_ms = now_ms();
    s_running = true;
    return ESP_OK;
}

esp_err_t mesh_esp_start(const mesh_esp_config_t *c, const char *id)
{
    esp_err_t e = mesh_esp_start_impl(c, id);
    s_start_done = true;                       /* after s_running was set (or the failure was torn down): the answer is final */
    return e;
}

bool mesh_esp_start_done(void)
{
    return s_start_done;
}

bool mesh_esp_running(void)
{
    return s_running;
}

sw_mesh_t *mesh_esp_engine(void)
{
    return &s_mesh;
}

bool mesh_esp_radio_apply(const sw_mesh_cfg_t *c)
{
    if (!s_running && s_task == NULL) {
        return false;
    }
    if (radio_apply(c) != ESP_OK) {
        (void)radio_apply(&s_cfg);                  /* put the previous channel and power back */
        return false;
    }
    s_cfg.channel = c->channel;
    s_cfg.tx_power_dbm = c->tx_power_dbm;
    return true;
}

int mesh_esp_tx_power_dbm(void)
{
    mesh_esp_radio_t r;
    mesh_esp_radio_info(&r);
    return r.up ? r.tx_power / 4 : s_cfg.tx_power_dbm;     /* quarter dBm units: 28 -> 7 */
}

static bool post(const cmd_item_t *c, uint32_t wait_ms)
{
    if (!s_running) {
        return false;
    }
    if (xQueueSend(s_cmdq, c, pdMS_TO_TICKS(wait_ms)) != pdTRUE) {
        s_st.cmd_q_drops++;
        return false;
    }
    return true;
}

bool mesh_esp_set_id(const char *id)
{
    bool ok;
    portENTER_CRITICAL(&s_mux);
    ok = sw_idslot_put(&s_idslot, id);         /* validates; always recorded, running or not */
    portEXIT_CRITICAL(&s_mux);
    if (ok) {
        wake_mesh_task();                      /* no-op until the task exists: its first loop takes the id anyway */
    }
    return ok;
}

bool mesh_esp_set_state(const uint8_t *blob, size_t len)
{
    cmd_item_t c;
    if (len > SW_AIR_STATE_MAX || (len > 0 && blob == NULL)) {
        return false;
    }
    memset(&c, 0, sizeof c);
    c.kind = CMD_SET_STATE;
    c.len = (uint16_t)len;
    if (len > 0) {
        memcpy(c.data, blob, len);
    }
    return post(&c, 0);
}

bool mesh_esp_send(const uint8_t dst[SW_MAC_LEN], const uint8_t *payload, size_t len)
{
    cmd_item_t c;
    if (dst == NULL || len > SW_AIR_PAYLOAD_MAX || (len > 0 && payload == NULL)) {
        return false;
    }
    memset(&c, 0, sizeof c);
    c.kind = CMD_SEND;
    memcpy(c.mac, dst, SW_MAC_LEN);
    c.len = (uint16_t)len;
    if (len > 0) {
        memcpy(c.data, payload, len);
    }
    return post(&c, 0);
}

bool mesh_esp_broadcast(const uint8_t *payload, size_t len)
{
    cmd_item_t c;
    if (len > SW_AIR_PAYLOAD_MAX || (len > 0 && payload == NULL)) {
        return false;
    }
    memset(&c, 0, sizeof c);
    c.kind = CMD_BROADCAST;
    c.len = (uint16_t)len;
    if (len > 0) {
        memcpy(c.data, payload, len);
    }
    return post(&c, 0);
}

bool mesh_esp_set_radio(uint8_t channel, uint8_t tx_power_dbm)
{
    cmd_item_t c;
    if ((channel != 0 && (channel < SW_CFG_CHANNEL_MIN || channel > SW_CFG_CHANNEL_MAX)) ||
        (tx_power_dbm != 0 && (tx_power_dbm < SW_CFG_TXPOWER_MIN || tx_power_dbm > SW_CFG_TXPOWER_MAX))) {
        return false;
    }
    memset(&c, 0, sizeof c);
    c.kind = CMD_SET_RADIO;
    c.chan = channel;
    c.power = tx_power_dbm;
    return post(&c, 0);
}

void mesh_esp_stats(mesh_esp_stats_t *out)
{
    *out = s_st;                               /* aligned u32 fields: no torn values, only a slightly skewed set */
    out->heap_free = esp_get_free_heap_size();
    out->heap_min = esp_get_minimum_free_heap_size();
    out->task_stack_hwm = s_task != NULL ? (uint32_t)uxTaskGetStackHighWaterMark(s_task) : 0;
}

void mesh_esp_snapshot(mesh_esp_snapshot_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_snap;
    portEXIT_CRITICAL(&s_mux);
}

void mesh_esp_radio_info(mesh_esp_radio_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_radio;
    portEXIT_CRITICAL(&s_mux);
}
