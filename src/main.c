/* swarm-esp32-fw: ESP32 mesh-gateway firmware: UART protocol v1 + OTA with rollback (link task), and the ESP-NOW mesh
 * (components/mesh_esp: its own task, brought up in app_main in parallel to the link task; `hello` waits for the bring-up result,
 * bounded, because its `caps` must say whether the mesh is really up).
 * The release build adds NO output on UART0: only contract messages. The mesh_dbg lines exist in env:esp32dev_meshtest. */
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal_esp.h"
#include "identity.h"
#include "mesh_esp.h"
#include "ota_backend.h"
#include "sw_session.h"
#if SW_MESHTEST
#include "mesh_dbg.h"
#else
#include "mesh_link.h"
#endif

#define LINK_TASK_STACK  8192     /* all big buffers are static: no 4 KB arrays on a task stack */
#define LINK_TASK_PRIO   5
#define READ_TIMEOUT_MS  20       /* also the cadence of the OTA silence check */
#define HELLO_MESH_WAIT_MS  1500  /* `hello` waits at most this long for the radio bring-up result (caps), contract 3: hello <= 3 s after reset */
#define HELLO_MESH_POLL_MS  10

static sw_session_t s_session;    /* ~7 KB: parser + JSON scratch live in BSS */
static uint8_t s_rx[1024];
#if !SW_MESHTEST
static char s_line[SW_MSG_MAX];   /* one mesh line on its way to UART0 */
#endif

#if !SW_MESHTEST
/* `hello` carries `caps`, which must say whether the mesh is really up (contract 3, 11). The radio bring-up (mesh_esp_start, in
 * app_main, in parallel to this task) takes a few hundred ms; wait for its result, but never longer than HELLO_MESH_WAIT_MS so a
 * stuck bring-up cannot push `hello` past the contract's 3 s. A bring-up that is still running at the deadline is reported as no
 * mesh (`caps` ["ota"]): never claim what is not there. `info` always reports the live state. */
static void wait_for_mesh_result(void)
{
    for (uint32_t waited = 0; !mesh_esp_start_done() && waited < HELLO_MESH_WAIT_MS; waited += HELLO_MESH_POLL_MS) {
        vTaskDelay(pdMS_TO_TICKS(HELLO_MESH_POLL_MS));
    }
}
#endif

static void link_task(void *arg)
{
    (void)arg;
#if !SW_MESHTEST
    wait_for_mesh_result();
#endif
    sw_session_send_hello(&s_session);              /* exactly once, at 115200 */
    for (;;) {
#if SW_MESHTEST
        const uint32_t wait_ms = READ_TIMEOUT_MS;
#else
        /* mesh lines waiting: do not sit in the read for 20 ms, the writes below pace the loop (about 25 ms per 290-byte line) */
        const uint32_t wait_ms = mesh_link_pending() ? 0 : READ_TIMEOUT_MS;
#endif
        int n = hal_esp_uart_read(s_rx, sizeof s_rx, wait_ms);
        if (n > 0) {
#if SW_MESHTEST
            if (!sw_session_ota_active(&s_session)) {
                mesh_dbg_feed(s_rx, (size_t)n);          /* test-only dbg_* commands; the session sees the same bytes */
            }
#endif
            sw_session_feed(&s_session, s_rx, (size_t)n);
        }
        sw_session_tick(&s_session);
#if !SW_MESHTEST
        /* The link task is the ONLY writer of UART0. Mesh lines (replies first) go out here, between the reads, at most two
         * per loop so a ping or info reply never waits behind more than about 50 ms of them. During an OTA the adapter is
         * paused and returns nothing: not a byte of mesh traffic can reach the transfer baud rate. */
        for (int i = 0; i < 2 && !sw_session_ota_active(&s_session); i++) {
            int len = mesh_link_poll(s_line, sizeof s_line);
            if (len <= 0) {
                break;
            }
            g_hal_esp.tx(NULL, (const uint8_t *)s_line, (size_t)len);
        }
#endif
    }
}

static void start_mesh(void)
{
    sw_ident_t ident;
    mesh_esp_config_t cfg;
    identity_fill(&ident);                               /* the drone id from NVS ("" until set_id) */
    mesh_esp_config_default(&cfg);
#if SW_MESHTEST
    mesh_dbg_install(&cfg);
#else
    mesh_link_hooks(&cfg);
#endif
    /* A failed radio bring-up leaves the v1 firmware running without a mesh (the mesh_esp API then returns false). */
    (void)mesh_esp_start(&cfg, ident.id);
}

void app_main(void)
{
    identity_init();
    ota_backend_init();                              /* arms the 30 s rollback deadline if pending */
    hal_esp_uart_init();
    sw_session_init(&s_session, &g_hal_esp, NULL);
#if !SW_MESHTEST
    mesh_link_init();
    sw_session_set_mesh(&s_session, &g_mesh_link, NULL);
#endif
    xTaskCreate(link_task, "link", LINK_TASK_STACK, NULL, LINK_TASK_PRIO, NULL);
    start_mesh();
}
