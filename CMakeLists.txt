cmake_minimum_required(VERSION 3.16.0)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# PROJECT_VER comes from version.txt, written on every build by tools/pio_version.py (git describe).
project(swarm-esp32-fw)
