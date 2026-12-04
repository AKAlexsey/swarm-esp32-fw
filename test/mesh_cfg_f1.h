/* The pace the F1 tests were written for (announce 500 ms, peer timeout 2 s, state 10 Hz, an empty id still sends).
 * All of these values are valid in the contract ranges; they only differ from the contract defaults, which the
 * tests of the contract behaviour use (sw_mesh_cfg_default). */
#pragma once
#include "sw_mesh_cfg.h"

static inline void cfg_f1(sw_mesh_cfg_t *c)
{
    sw_mesh_cfg_default(c);
    c->announce_ms = 500;
    c->peer_timeout_ms = 2000;
    c->state_hz = 10;
    c->tx_requires_id = false;
}
