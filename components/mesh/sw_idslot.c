#include "sw_idslot.h"

#include <string.h>

void sw_idslot_init(sw_idslot_t *s)
{
    memset(s, 0, sizeof *s);
}

bool sw_idslot_put(sw_idslot_t *s, const char *id)
{
    if (id == NULL || !sw_air_id_valid(id)) {
        return false;
    }
    strcpy(s->id, id);              /* length checked by sw_air_id_valid */
    s->pending = true;
    return true;
}

bool sw_idslot_take(sw_idslot_t *s, char out[SW_ID_MAX + 1])
{
    if (!s->pending) {
        return false;
    }
    strcpy(out, s->id);
    s->pending = false;
    return true;
}
