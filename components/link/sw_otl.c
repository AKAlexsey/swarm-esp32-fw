#include "sw_otl.h"

#include <string.h>

bool sw_otl_is_hex64(const char *s)
{
    size_t n = 0;
    for (; s[n]; n++) {
        char c = s[n];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) {
            return false;
        }
    }
    return n == 64;
}

bool sw_id_valid(const char *s)
{
    size_t n = 0;
    for (; s[n]; n++) {
        char c = s[n];
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) {
            return false;
        }
    }
    return n >= 1 && n <= 16;
}

bool sw_otl_select_baud(int64_t req, uint32_t *out)
{
    static const uint32_t k_allowed[] = { 921600, 460800, 230400, 115200 };
    for (size_t i = 0; i < sizeof k_allowed / sizeof k_allowed[0]; i++) {
        if (req >= (int64_t)k_allowed[i]) {
            *out = k_allowed[i];
            return true;
        }
    }
    return false;
}

sw_otl_begin_t sw_otl_check_begin(int64_t size, uint32_t part_size, int64_t baud, int64_t chunk,
                                  sw_otl_params_t *out)
{
    if (size < 1 || size > (int64_t)part_size) {
        return SW_OTL_BEGIN_SIZE;
    }
    if (!sw_otl_select_baud(baud, &out->baud)) {
        return SW_OTL_BEGIN_BAUD;
    }
    out->size = (uint32_t)size;
    out->chunk = (uint16_t)(chunk > SW_OTA_CHUNK_MAX ? SW_OTA_CHUNK_MAX : chunk);
    return SW_OTL_BEGIN_OK;
}

void sw_otl_start(sw_otl_xfer_t *x, uint32_t size, uint16_t chunk)
{
    memset(x, 0, sizeof *x);
    x->size = size;
    x->chunk = chunk;
}

sw_otl_decision_t sw_otl_decide(const sw_otl_xfer_t *x, uint32_t seq, uint32_t len)
{
    if (seq == x->expected) {
        uint32_t remaining = x->size - x->received;
        if (len > remaining || (len != x->chunk && len != remaining)) {
            return SW_OTL_FATAL_SIZE;
        }
        return SW_OTL_WRITE;
    }
    if (x->expected > 0 && seq == x->expected - 1) {
        return SW_OTL_REACK;
    }
    return SW_OTL_NAK_SEQ;
}

void sw_otl_advance(sw_otl_xfer_t *x, uint32_t len)
{
    x->expected++;
    x->received += len;
}
