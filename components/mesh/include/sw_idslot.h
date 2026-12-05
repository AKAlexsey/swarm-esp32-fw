/* A one-slot mailbox for the drone id, between the task that stores the id (the link task: `set_id`, NVS write) and the task that
 * owns the engine (the mesh task). Pure C, no locking of its own: the caller serialises put() and take() (the ESP-32 glue does it
 * with its spinlock, the host tests are single-threaded).
 *
 * Why it exists (F3c 1): a `set_id` that arrives while the radio is still coming up used to be posted to a command queue that did not
 * exist yet; the post failed, the engine kept the id it had been started with (the NVS id read BEFORE the bring-up), and the board
 * stayed silent on the mesh until the next reboot. The slot has no "not running" state: put() always records the id, and the mesh
 * task takes it on every pass, so the engine always ends up with the id that was stored last. Only the newest id is kept (a second
 * put replaces an unread first one), which is exactly what NVS holds. */
#pragma once
#include <stdbool.h>

#include "sw_air.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    char id[SW_ID_MAX + 1];
    bool pending;
} sw_idslot_t;

void sw_idslot_init(sw_idslot_t *s);
/* Record `id` ("" or [A-Z0-9_]{1,16}, as sw_air_id_valid) as the id the engine must take. false (nothing recorded) for an invalid id. */
bool sw_idslot_put(sw_idslot_t *s, const char *id);
/* If an id is waiting: copy it to `out` (SW_ID_MAX + 1 bytes), clear the flag, return true. Otherwise false and `out` is untouched. */
bool sw_idslot_take(sw_idslot_t *s, char out[SW_ID_MAX + 1]);

#ifdef __cplusplus
}
#endif
