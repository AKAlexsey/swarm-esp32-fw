/* Ranging module: an empty implementation with the final interface. Pure C.
 *
 * What a UWB implementation will plug in here (nothing of it exists in F1, no hardware code):
 *   - the module's pins, kept free on both boards (README "Pin plan (UWB-ready)"): VSPI SCK 18 / MISO 19 / MOSI 23,
 *     CS 4, IRQ 35, RST 27, optional UART2 17/16;
 *   - the slot schedule: ranging slots are placed on the mesh time base (sw_timebase), so every node agrees when
 *     a POLL / RESP / FINAL exchange happens; the schedule itself travels in SW_AIR_RANGE_SCHED frames;
 *   - the air frame types SW_AIR_RANGE_POLL / RESP / FINAL / REPORT / SCHED (0x10..0x14), which sw_mesh decodes and
 *     hands to sw_ranging_on_frame() without interpreting the payload;
 *   - the capability bit SW_AIR_CAP_RANGING, which sw_ranging_caps() will start to return and ANNOUNCE will advertise.
 * Today: the reserved frames are only counted and the capability bit stays 0. */
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "sw_air.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t rx_poll, rx_resp, rx_final, rx_report, rx_sched;   /* reserved frames received */
    uint32_t rx_other;               /* reserved block values without a name yet (0x15..0x1F) */
    uint32_t ticks;
} sw_ranging_t;

void sw_ranging_init(sw_ranging_t *r);
/* type is one of the SW_AIR_RANGE_* values; payload is valid only during the call */
void sw_ranging_on_frame(sw_ranging_t *r, uint8_t type, const uint8_t src[SW_MAC_LEN], const uint8_t *payload, size_t len);
/* called from the engine's tick with the current mesh time; a no-op for now */
void sw_ranging_tick(sw_ranging_t *r, uint32_t mesh_now_ms);
/* ANNOUNCE capability bits contributed by this module (0 until UWB exists) */
uint16_t sw_ranging_caps(const sw_ranging_t *r);
uint32_t sw_ranging_rx_total(const sw_ranging_t *r);

#ifdef __cplusplus
}
#endif
