/* swarm-esp32-fw: ESP32 mesh-gateway firmware: UART protocol v1 + OTA with rollback (link task), and the ESP-NOW mesh
 * (components/mesh_esp: its own task, started after the link task so `hello` is never delayed by the radio bring-up).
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
#endif

#define LINK_TASK_STACK  8192     /* all big buffers are static: no 4 KB arrays on a task stack */
#define LINK_TASK_PRIO   5
#define READ_TIMEOUT_MS  20       /* also the cadence of the OTA silence check */

static sw_session_t s_session;    /* ~7 KB: parser + JSON scratch live in BSS */
static uint8_t s_rx[1024];

static void link_task(void *arg)
{
    (void)arg;
    sw_session_send_hello(&s_session);              /* exactly once, at 115200 */
    for (;;) {
        int n = hal_esp_uart_read(s_rx, sizeof s_rx, READ_TIMEOUT_MS);
        if (n > 0) {
#if SW_MESHTEST
            if (!sw_session_ota_active(&s_session)) {
                mesh_dbg_feed(s_rx, (size_t)n);          /* test-only dbg_* commands; the session sees the same bytes */
            }
#endif
            sw_session_feed(&s_session, s_rx, (size_t)n);
        }
        sw_session_tick(&s_session);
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
    xTaskCreate(link_task, "link", LINK_TASK_STACK, NULL, LINK_TASK_PRIO, NULL);
    start_mesh();
}
