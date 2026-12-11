cmake_minimum_required(VERSION 3.20)
project(CombustionEngineModel LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Audio playback backend for engine_audio_synthesis.hpp: WinMM on Windows, ALSA on Linux, silent otherwise.
add_library(engine_audio STATIC src/engine_audio_output.cpp)
target_include_directories(engine_audio PUBLIC src)
if(WIN32)
    target_link_libraries(engine_audio PRIVATE winmm)
elseif(UNIX AND NOT APPLE)
    find_package(ALSA)
    if(ALSA_FOUND)
        target_compile_definitions(engine_audio PRIVATE ENGINE_AUDIO_USE_ALSA)
        target_link_libraries(engine_audio PRIVATE ALSA::ALSA)
    else()
        message(WARNING "ALSA not found (install libasound2-dev / alsa-lib-devel): engine audio will be silent")
    endif()
endif()

# Dashboard window (gui.cpp) drawn with raylib: an installed raylib 5.5 is used if found, otherwise it is
# downloaded. On Linux raylib needs the X11/OpenGL development packages (libx11-dev libxrandr-dev
# libxinerama-dev libxcursor-dev libxi-dev libgl1-mesa-dev).
find_package(raylib 5.5 QUIET)
if(NOT raylib_FOUND)
    include(FetchContent)
    set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(raylib
        URL https://github.com/raysan5/raylib/archive/refs/tags/5.5.tar.gz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(raylib)
endif()
add_library(engine_gui STATIC src/gui.cpp)
target_include_directories(engine_gui PUBLIC src)
target_link_libraries(engine_gui PRIVATE raylib)

add_executable(CombustionEngineModel src/main.cpp)
target_include_directories(CombustionEngineModel PRIVATE src)
target_link_libraries(CombustionEngineModel PRIVATE engine_audio engine_gui)

include(CTest)
if(BUILD_TESTING)
    add_executable(fuel_composition_tests tests/fuel_composition_tests.cpp)
    target_include_directories(fuel_composition_tests PRIVATE src)
    target_link_libraries(fuel_composition_tests PRIVATE engine_audio)
    add_test(NAME fuel_composition COMMAND fuel_composition_tests)
endif()