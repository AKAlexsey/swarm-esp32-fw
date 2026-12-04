# ESP-IDF glue that runs the pure-C mesh engine (components/mesh) on the ESP-NOW radio: Wi-Fi/ESP-NOW bring-up,
# the callbacks (queue only), the mesh task that owns the engine, the command queue for other tasks.
# mesh_dbg.c is the test-only UART0 reporter: its whole body is under `#if SW_MESHTEST` (env:esp32dev_meshtest).
idf_component_register(
    SRCS "mesh_esp.c" "mesh_dbg.c"
    INCLUDE_DIRS "include"
    REQUIRES mesh
    PRIV_REQUIRES link esp_wifi esp_netif esp_event esp_timer esp_system esp_hw_support freertos driver
)
