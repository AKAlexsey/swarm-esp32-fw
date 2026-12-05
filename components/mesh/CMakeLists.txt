# Pure-C ESP-NOW mesh core (air codec, peer table, engine, time base, ranging stub). No ESP-IDF dependencies:
# the same sources are compiled by the host tests in test/. The radio glue (Wi-Fi/ESP-NOW init, callbacks)
# is a later task and will live in another component that REQUIRES this one.
idf_component_register(
    SRCS "sw_air.c" "sw_idslot.c" "sw_mesh_cfg.c" "sw_peers.c" "sw_timebase.c" "sw_ranging.c" "sw_mesh.c"
    INCLUDE_DIRS "include"
)
