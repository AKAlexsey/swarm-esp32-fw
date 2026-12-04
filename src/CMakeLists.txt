idf_component_register(
    SRCS "main.c" "hal_esp.c" "mesh_link.c"
    REQUIRES link identity ota mesh mesh_esp
    PRIV_REQUIRES driver esp_timer esp_system
)
