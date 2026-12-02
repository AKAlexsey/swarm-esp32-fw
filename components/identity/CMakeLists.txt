idf_component_register(
    SRCS "identity.c"
    INCLUDE_DIRS "include"
    REQUIRES link
    PRIV_REQUIRES nvs_flash esp_system esp_app_format app_update esp_partition bootloader_support esp_hw_support
)
