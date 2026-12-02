#pragma once
#include "sw_session.h"

/* UART0 + OTA + identity wiring for sw_session (ESP32 only). */
extern const sw_hal_t g_hal_esp;
void hal_esp_uart_init(void);                         /* driver on UART0, 115200 8N1, 16 KB RX ring */
int  hal_esp_uart_read(uint8_t *buf, size_t cap, uint32_t timeout_ms);
