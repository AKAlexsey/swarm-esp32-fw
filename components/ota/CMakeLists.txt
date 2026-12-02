idf_component_register(
    SRCS "ota_backend.c"
    INCLUDE_DIRS "include"
    REQUIRES identity
    PRIV_REQUIRES app_update esp_partition esp_timer esp_system mbedtls freertos
)
