idf_component_register(
    SRCS "main.c" "hal_esp.c"
    REQUIRES link identity ota
    PRIV_REQUIRES driver esp_timer esp_system
)
