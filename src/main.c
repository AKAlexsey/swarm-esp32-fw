/* swarm-esp32-fw: ESP32 mesh-gateway firmware, step C1 + C2 (UART protocol, OTA with rollback).
 * No Wi-Fi / ESP-NOW is initialised here (reserved for the mesh module). UART0 carries only contract messages. */
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal_esp.h"
#include "identity.h"
#include "ota_backend.h"
#include "sw_session.h"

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
            sw_session_feed(&s_session, s_rx, (size_t)n);
        }
        sw_session_tick(&s_session);
    }
}

void app_main(void)
{
    identity_init();
    ota_backend_init();                              /* arms the 30 s rollback deadline if pending */
    hal_esp_uart_init();
    sw_session_init(&s_session, &g_hal_esp, NULL);
    xTaskCreate(link_task, "link", LINK_TASK_STACK, NULL, LINK_TASK_PRIO, NULL);
}
