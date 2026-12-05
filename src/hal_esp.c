#include "hal_esp.h"

#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "identity.h"
#include "mesh_esp.h"
#include "ota_backend.h"

#define LINK_UART        UART_NUM_0
#define RX_RING_BYTES    16384    /* > 4 frames of 4096 at 921600 while a 4 KB flash write blocks the task */

void hal_esp_uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = SW_BAUD_DEFAULT,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    /* tx buffer 0: uart_write_bytes blocks until every byte is in the FIFO, so uart_wait_tx_done is exact.
     * ESP_INTR_FLAG_IRAM: the RX ISR keeps running while flash is being written (CONFIG_UART_ISR_IN_IRAM). */
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART, RX_RING_BYTES, 0, 0, NULL, ESP_INTR_FLAG_IRAM));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART, 1, 3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

int hal_esp_uart_read(uint8_t *buf, size_t cap, uint32_t timeout_ms)
{
    return uart_read_bytes(LINK_UART, buf, cap, pdMS_TO_TICKS(timeout_ms));
}

static void h_tx(void *c, const uint8_t *b, size_t n) { (void)c; uart_write_bytes(LINK_UART, b, n); }
static void h_drain(void *c) { (void)c; uart_wait_tx_done(LINK_UART, pdMS_TO_TICKS(1000)); }
static void h_baud(void *c, uint32_t baud) { (void)c; uart_set_baudrate(LINK_UART, baud); }
static void h_flush(void *c) { (void)c; uart_flush_input(LINK_UART); }
static uint32_t h_now(void *c) { (void)c; return (uint32_t)(esp_timer_get_time() / 1000); }
static void h_ident(void *c, sw_ident_t *o) { (void)c; identity_fill(o); }
/* The only link-layer hook the mesh needs: a persisted id also reaches the mesh task, through its id mailbox (F3c 1): recorded even
 * while the radio is still coming up, and applied by the mesh task on its next loop. The reply to the Pi does not depend on the mesh. */
static bool h_set_id(void *c, const char *id)
{
    (void)c;
    bool ok = identity_set_id(id);
    if (ok) {
        (void)mesh_esp_set_id(id);
    }
    return ok;
}
static void h_reboot(void *c) { (void)c; esp_restart(); }
static uint32_t h_part(void *c) { (void)c; return ota_be_part_size(); }
static bool h_pending(void *c) { (void)c; return ota_be_pending(); }
static bool h_begin(void *c, uint32_t n) { (void)c; return ota_be_begin(n); }
static bool h_write(void *c, const uint8_t *d, size_t n) { (void)c; return ota_be_write(d, n); }
static void h_abort(void *c) { (void)c; ota_be_abort(); }
static bool h_commit(void *c, const char *hex) { (void)c; return ota_be_commit(hex); }
static bool h_confirm(void *c) { (void)c; return ota_be_confirm(); }
static void h_sstart(void *c) { (void)c; ota_be_sha_start(); }
static void h_supd(void *c, const uint8_t *d, size_t n) { (void)c; ota_be_sha_update(d, n); }
static void h_sfin(void *c, char o[65]) { (void)c; ota_be_sha_finish_hex(o); }

const sw_hal_t g_hal_esp = {
    h_tx, h_drain, h_baud, h_flush, h_now, h_ident, h_set_id, h_reboot,
    h_part, h_pending, h_begin, h_write, h_abort, h_commit, h_confirm, h_sstart, h_supd, h_sfin,
};
