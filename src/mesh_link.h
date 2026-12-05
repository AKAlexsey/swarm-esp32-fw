/* UART protocol v2 glue on the ESP32: owns the sw_mesh_uart adapter (components/link) and connects it to the mesh task
 * (hooks) and to the link task (session link, line polling). All the logic is in the adapter; this file only supplies the
 * lock, the radio hooks and the wiring. Not part of env:esp32dev_meshtest, whose UART0 belongs to the test reporter. */
#pragma once
#include <stdbool.h>

#include "mesh_esp.h"
#include "sw_session.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Before the link task starts: create the lock and initialise the adapter. */
void mesh_link_init(void);
/* Before mesh_esp_start(): route the engine's events, radio frames and ticks through the adapter. */
void mesh_link_hooks(mesh_esp_config_t *cfg);
/* The session's view of the mesh (commands in, OTA pause). */
extern const sw_mesh_link_t g_mesh_link;

/* Link task: the next line to write to UART0, 0 if none (or paused for an OTA). cap must be SW_MSG_MAX. */
int  mesh_link_poll(char *out, size_t cap);
bool mesh_link_pending(void);
/* The radio is up and the adapter is serving the mesh (what `caps` says): the link task uses its short read slice then. */
bool mesh_link_running(void);

#ifdef __cplusplus
}
#endif
