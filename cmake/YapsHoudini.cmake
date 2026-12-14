# Finds Houdini and provides yaps_add_plugin(), following the houdini_plugins setup:
# Houdini_ROOT from REZ_HOUDINI_ROOT (rez) or $HFS, the HDK's own toolkit/cmake files
# for the `Houdini` target, C++20 for Houdini 22 / C++17 for 21, install into houdini/dso.

if(DEFINED ENV{REZ_HOUDINI_ROOT})
    set(_houdini_root_default "$ENV{REZ_HOUDINI_ROOT}")
else()
    set(_houdini_root_default "$ENV{HFS}")
endif()
set(Houdini_ROOT "${_houdini_root_default}" CACHE PATH "Root directory of the Houdini installation")
if(NOT EXISTS "${Houdini_ROOT}/toolkit/cmake/HoudiniConfig.cmake")
    message(FATAL_ERROR "Houdini not found: set REZ_HOUDINI_ROOT (rez) or Houdini_ROOT / HFS.")
endif()

# Sets version_major etc.; HoudiniConfig.cmake creates the `Houdini` target (only once)
# and houdini_generate_proto_headers().
include(${Houdini_ROOT}/toolkit/cmake/HoudiniConfigVersion.cmake)
if(NOT TARGET Houdini)
    include(${Houdini_ROOT}/toolkit/cmake/HoudiniConfig.cmake)
endif()
message(STATUS "YAPS: building for Houdini ${PACKAGE_VERSION} (${Houdini_ROOT})")

if(version_major GREATER_EQUAL 22)
    set(YAPS_CXX_STANDARD 20)
else()
    set(YAPS_CXX_STANDARD 17)
endif()

if(DEFINED ENV{REZ_BUILD_PROJECT_VERSION})
    set(YAPS_VERSION "$ENV{REZ_BUILD_PROJECT_VERSION}")
else()
    set(YAPS_VERSION "dev")
endif()

# Off by default: the Houdini target doesn't link TBB or openvdb_sesi (Houdini
# loads them itself), so --no-undefined fails on their symbols. Turn it on to
# hunt for symbols that are really missing, and ignore the tbb/openvdb ones.
option(YAPS_NO_UNDEFINED "Linux: refuse to link plug-ins with undefined symbols" OFF)

# yaps_add_plugin(<target> SOURCES <files...> [PROTO <files with DS strings...>])
function(yaps_add_plugin target)
    cmake_parse_arguments(ARG "" "" "SOURCES;PROTO" ${ARGN})

    add_library(${target} SHARED ${ARG_SOURCES})

    if(ARG_PROTO)
        # Generates <file>.proto.h into the build dir from each node's DS parameter string.
        houdini_generate_proto_headers(FILES ${ARG_PROTO})
        target_include_directories(${target} PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
    endif()

    target_include_directories(${target} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_definitions(${target} PRIVATE YAPS_VERSION="${YAPS_VERSION}")
    target_link_libraries(${target} PRIVATE Houdini)

    # Fail at link time on undefined symbols instead of when Houdini loads or
    # uses the plug-in (the default for shared libraries on Linux).
    if(YAPS_NO_UNDEFINED AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_link_options(${target} PRIVATE "LINKER:--no-undefined")
    endif()

    set_target_properties(${target} PROPERTIES
        CXX_STANDARD ${YAPS_CXX_STANDARD}
        CXX_STANDARD_REQUIRED ON
        PREFIX ""
        POSITION_INDEPENDENT_CODE ON)

    install(TARGETS ${target}
        LIBRARY DESTINATION houdini/dso
        RUNTIME DESTINATION houdini/dso)
endfunction()
