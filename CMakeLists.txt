cmake_minimum_required(VERSION 3.16.0)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# PROJECT_VER comes from version.txt, written on every build by tools/pio_version.py (git describe).
# env:esp32dev_meshtest (-DSW_MESHTEST=1 via board_build.cmake_extra_args) reads version.meshtest.txt instead: the same
# string with a "-meshtest" suffix, so a test image can never report the same `fw` as a release.
if(SW_MESHTEST)
    set(_ver_file "${CMAKE_CURRENT_LIST_DIR}/version.meshtest.txt")
    file(STRINGS "${_ver_file}" PROJECT_VER LIMIT_COUNT 1)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_ver_file}")
endif()
project(swarm-esp32-fw)
