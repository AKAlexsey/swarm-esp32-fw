/* Test-only reporter and command tap for env:esp32dev_meshtest (SW_MESHTEST=1). NOT part of any contract and never
 * built into a release: with SW_MESHTEST unset this header declares nothing and mesh_dbg.c is empty.
 *
 * It adds, on UART0, only lines that start with {"evt":"dbg_ ... and accepts three test-only commands
 * (documented in README "Mesh test build"): dbg_send, dbg_state, dbg_radio. */
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "mesh_esp.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(SW_MESHTEST) && SW_MESHTEST
/* Before mesh_esp_start(): installs the event sink and the 1 Hz status hook into *c and starts the UART writer task. */
void mesh_dbg_install(mesh_esp_config_t *c);
/* The link task offers every received UART0 chunk here (never while an OTA transfer is running). It looks for lines
 * with a dbg_* "cmd"; the v1 session still sees the same bytes and answers them with its usual unknown_cmd error. */
void mesh_dbg_feed(const uint8_t *buf, size_t n);
#endif

#ifdef __cplusplus
}
#endif
