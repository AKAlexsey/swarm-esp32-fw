# Pure-C protocol layer (parser, JSON, commands, OTA decisions, session). No ESP-IDF dependencies:
# the same sources are compiled by the host tests in test/.
idf_component_register(
    SRCS "sw_cmd.c" "sw_crc32.c" "sw_fmt.c" "sw_lp.c" "sw_mj.c" "sw_mesh_uart.c" "sw_nvs.c" "sw_otl.c" "sw_session.c"
    INCLUDE_DIRS "include"
    REQUIRES mesh
)
