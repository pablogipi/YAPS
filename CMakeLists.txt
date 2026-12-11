cmake_minimum_required(VERSION 3.16)

# YAPS - Yet Another Particle Solver.
# Rez:      rez build --install           (one variant per Houdini build, see package.py)
# No rez:   cmake -S . -B build -DHoudini_ROOT=$HFS && cmake --build build
#           cmake --install build --prefix <dir>   then add <dir>/houdini to HOUDINI_PATH

project(yaps LANGUAGES CXX)

# OPTIONAL so a plain cmake build outside rez also works.
include(RezBuild OPTIONAL)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(YapsHoudini)

# Build the old v0.2 SOP alongside the new verbs while we port and compare.
option(YAPS_BUILD_LEGACY "Build the legacy YAPS v0.2 SOP (SOP_YAPS)" ON)

add_subdirectory(src)
if(YAPS_BUILD_LEGACY)
    add_subdirectory(legacy)
endif()
