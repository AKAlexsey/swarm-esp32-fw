#include "mesh_link.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sw_mesh_uart.h"

static sw_mesh_uart_t   s_mu;                  /* queues, command ring, scratch: see README "UART v2 queues" for the sizes */
static StaticSemaphore_t s_lock_buf;
static SemaphoreHandle_t s_lock;
static bool              s_ready;

/* One short critical section per queue operation (a memcpy of at most 512 bytes): a mutex, taken by the link task and the
 * mesh task only. Never taken in the Wi-Fi task or an ISR. */
static void l_lock(void *c) { (void)c; xSemaphoreTake(s_lock, portMAX_DELAY); }
static void l_unlock(void *c) { (void)c; xSemaphoreGive(s_lock); }
static bool l_configure(void *c, const sw_mesh_cfg_t *cfg) { (void)c; return mesh_esp_radio_apply(cfg); }
static int  l_power(void *c) { (void)c; return mesh_esp_tx_power_dbm(); }

static void h_rx(void *c, const uint8_t src[SW_MAC_LEN], int8_t rssi, const uint8_t *buf, size_t len)
{
    sw_mesh_uart_radio_rx(c, src, rssi, buf, len);
}

static void h_tick(void *c, sw_mesh_t *m)
{
    (void)m;
    sw_mesh_uart_cycle(c);
}

static bool g_cmd(void *c, const sw_cmd_t *cmd)
{
    (void)c;
    return s_ready && mesh_esp_running() && sw_mesh_uart_submit(&s_mu, cmd);
}

static void g_pause(void *c, bool paused)
{
    (void)c;
    if (s_ready) {
        sw_mesh_uart_pause(&s_mu, paused);
    }
}

static bool g_up(void *c)
{
    (void)c;
    return s_ready && mesh_esp_running();                /* the radio came up: this is what `caps` says */
}

const sw_mesh_link_t g_mesh_link = {g_cmd, g_pause, g_up};

void mesh_link_init(void)
{
    static const sw_mesh_uart_hal_t hal = {l_lock, l_unlock, l_configure, l_power, NULL};
    s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);
    sw_mesh_uart_init(&s_mu, mesh_esp_engine(), &hal);
    s_ready = true;
}

void mesh_link_hooks(mesh_esp_config_t *cfg)
{
    cfg->hooks.sink = &sw_mesh_uart_sink;
    cfg->hooks.sink_ctx = &s_mu;
    cfg->hooks.rx = h_rx;
    cfg->hooks.tick = h_tick;
    cfg->hooks.drv_ctx = &s_mu;
}

int mesh_link_poll(char *out, size_t cap)
{
    return s_ready ? sw_mesh_uart_poll(&s_mu, out, cap) : 0;
}

bool mesh_link_pending(void)
{
    return s_ready && sw_mesh_uart_pending(&s_mu);
}

bool mesh_link_running(void)
{
    return s_ready && mesh_esp_running();
}
