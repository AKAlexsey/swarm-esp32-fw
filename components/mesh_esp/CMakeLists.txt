# ESP-IDF glue that runs the pure-C mesh engine (components/mesh) on the ESP-NOW radio: Wi-Fi/ESP-NOW bring-up,
# the callbacks (queue only), the mesh task that owns the engine, the command queue for other tasks.
idf_component_register(
    SRCS "mesh_esp.c"
    INCLUDE_DIRS "include"
    REQUIRES mesh
    PRIV_REQUIRES esp_wifi esp_netif esp_event esp_timer esp_system esp_hw_support freertos
)
