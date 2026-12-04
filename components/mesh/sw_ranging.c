#include "sw_ranging.h"

#include <string.h>

void sw_ranging_init(sw_ranging_t *r)
{
    memset(r, 0, sizeof *r);
}

void sw_ranging_on_frame(sw_ranging_t *r, uint8_t type, const uint8_t src[SW_MAC_LEN], const uint8_t *payload, size_t len)
{
    (void)src;
    (void)payload;
    (void)len;
    switch (type) {
    case SW_AIR_RANGE_POLL:   r->rx_poll++;   break;
    case SW_AIR_RANGE_RESP:   r->rx_resp++;   break;
    case SW_AIR_RANGE_FINAL:  r->rx_final++;  break;
    case SW_AIR_RANGE_REPORT: r->rx_report++; break;
    case SW_AIR_RANGE_SCHED:  r->rx_sched++;  break;
    default:                  r->rx_other++;  break;
    }
}

void sw_ranging_tick(sw_ranging_t *r, uint32_t mesh_now_ms)
{
    (void)mesh_now_ms;
    r->ticks++;
}

uint16_t sw_ranging_caps(const sw_ranging_t *r)
{
    (void)r;
    return 0;
}

uint32_t sw_ranging_rx_total(const sw_ranging_t *r)
{
    return r->rx_poll + r->rx_resp + r->rx_final + r->rx_report + r->rx_sched + r->rx_other;
}
