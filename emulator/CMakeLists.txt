# Bench emulator of the LG-800 drive for an ESP32-WROOM-32 (docs/wiring.md, section 3).
# Build: idf.py set-target esp32 build   (its own build directory, separate from firmware/)
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(lg_emulator)
