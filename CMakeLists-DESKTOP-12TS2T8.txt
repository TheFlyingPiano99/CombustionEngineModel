cmake_minimum_required(VERSION 3.20)
project(CombustionEngineModel LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Audio playback backend for engine_audio_synthesis.hpp: WinMM on Windows, ALSA on Linux, silent otherwise.
add_library(engine_audio STATIC src/audio/engine_audio_output.cpp)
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
add_library(engine_gui STATIC src/ui/gui.cpp)
target_include_directories(engine_gui PUBLIC src)
target_link_libraries(engine_gui PRIVATE raylib)

# The engineer on the test stand: a VRM 1.0 anime character (pixiv's VRM1_Constraint_Twist_Sample, VRM Public
# License 1.0, redistribution and modification allowed) downloaded at configure time, with her skeleton, spring
# bones and expressions animated on the CPU. Without the file the 3D view falls back to a procedural engineer.
include(FetchContent)
FetchContent_Declare(nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(nlohmann_json)
set(ENGINE_CHARACTER_MODEL "${CMAKE_CURRENT_BINARY_DIR}/assets/engineer_girl.vrm")
set(engine_character_sha256 12C2B97E95E700783A6A550DC0EEE2D7880AEEDCCEF9AE67BC4C5A2F0F2631A2)
if(NOT EXISTS "${ENGINE_CHARACTER_MODEL}")
    file(DOWNLOAD
        https://raw.githubusercontent.com/vrm-c/vrm-specification/master/samples/VRM1_Constraint_Twist_Sample/vrm/VRM1_Constraint_Twist_Sample.vrm
        "${ENGINE_CHARACTER_MODEL}" EXPECTED_HASH SHA256=${engine_character_sha256} STATUS engine_character_download)
    list(GET engine_character_download 0 engine_character_download_code)
    if(NOT engine_character_download_code EQUAL 0)
        file(REMOVE "${ENGINE_CHARACTER_MODEL}")
        message(WARNING "Could not download the engineer character model: ${engine_character_download}")
    endif()
endif()
# More freely usable VRM avatars to choose from (the A key / AVATAR plate cycles through them):
#   Seed-san (VirtualCast, Inc., VRM Public License 1.0, credit required);
#   VRoid Studio sample models AvatarSample_A (hoodie) and AvatarSample_C (long coat) (pixiv Inc., free to use,
#   alter and redistribute under pixiv's sample model conditions of use), from a mirror pinned to one commit.
# Each entry is "file|url|sha256"; add more freely licensed models the same way.
set(ENGINE_AVATAR_DIR "${CMAKE_CURRENT_BINARY_DIR}/assets/avatars")
set(engine_vroid_samples https://raw.githubusercontent.com/madjin/vrm-samples/e16eb187100149a315ad92c3c9968f1d5baa6c7d/vroid/stable)
set(engine_avatar_downloads
    "Seed-san.vrm|https://raw.githubusercontent.com/vrm-c/vrm-specification/master/samples/Seed-san/vrm/Seed-san.vrm|624D0D554BC205BBDC33E22A68A2C3C20EDEBB3E573011EAD8878A65E5329B23"
    "AvatarSample_A.vrm|${engine_vroid_samples}/AvatarSample_A.vrm|B86B0B8A66D48911431D6F920A5211A974226F83AA672ECA3F3DFADE58AC346E"
    "AvatarSample_C.vrm|${engine_vroid_samples}/AvatarSample_C.vrm|395D5B04696E888F07BC856AE01BF72A974B7E773132C7443DC59D1688045B8A")
foreach(engine_avatar IN LISTS engine_avatar_downloads)
    string(REPLACE "|" ";" engine_avatar "${engine_avatar}")
    list(GET engine_avatar 0 engine_avatar_name)
    list(GET engine_avatar 1 engine_avatar_url)
    list(GET engine_avatar 2 engine_avatar_sha256)
    set(engine_avatar_file "${ENGINE_AVATAR_DIR}/${engine_avatar_name}")
    if(NOT EXISTS "${engine_avatar_file}")
        file(DOWNLOAD "${engine_avatar_url}" "${engine_avatar_file}"
            EXPECTED_HASH SHA256=${engine_avatar_sha256} STATUS engine_avatar_download)
        list(GET engine_avatar_download 0 engine_avatar_download_code)
        if(NOT engine_avatar_download_code EQUAL 0)
            file(REMOVE "${engine_avatar_file}")
            message(WARNING "Could not download the avatar ${engine_avatar_name}: ${engine_avatar_download}")
        endif()
    endif()
endforeach()
add_library(engine_character STATIC src/character/character_model.cpp src/character/character_animation.cpp)
target_include_directories(engine_character PUBLIC src)
target_link_libraries(engine_character PRIVATE nlohmann_json::nlohmann_json)

add_executable(CombustionEngineModel src/app/main.cpp)
target_include_directories(CombustionEngineModel PRIVATE src)
target_link_libraries(CombustionEngineModel PRIVATE engine_audio engine_gui)

option(ENGINE_VULKAN_VIEW "Build the fullscreen Vulkan workshop" ON)
if(ENGINE_VULKAN_VIEW)
    find_package(Vulkan REQUIRED)
    find_program(ENGINE_GLSLC glslc HINTS "$ENV{VULKAN_SDK}/Bin" REQUIRED)
    if(NOT TARGET glfw)
        find_package(glfw3 3.3 REQUIRED)
    endif()
    set(engine_shader_dir "${CMAKE_CURRENT_BINARY_DIR}/engine_shaders")
    file(MAKE_DIRECTORY "${engine_shader_dir}")
    foreach(name IN ITEMS engine_scene.vert engine_scene.frag xray_glass.frag character.vert character.frag
                          character_outline.vert character_outline.frag dust.frag fullscreen.vert motion_blur.frag
                          propeller_blur.vert propeller_blur.frag workshop_ui.vert workshop_ui.frag)
        set(source "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/${name}")
        set(shader "${engine_shader_dir}/${name}.spv")
        add_custom_command(OUTPUT "${shader}" COMMAND "${ENGINE_GLSLC}" "${source}" -o "${shader}"
                           DEPENDS "${source}" "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/lighting.glsl" VERBATIM)
        list(APPEND engine_shaders "${shader}")
    endforeach()
    add_custom_target(engine_view_shaders DEPENDS ${engine_shaders})
    add_dependencies(CombustionEngineModel engine_view_shaders)
    target_sources(CombustionEngineModel PRIVATE src/render/vulkan_engine_view.cpp src/render/engine_scene.cpp src/audio/workshop_radio.cpp)
    target_sources(engine_gui PRIVATE src/ui/workshop_ui.cpp)
    target_compile_definitions(engine_gui PUBLIC ENGINE_VULKAN_VIEW)
    target_link_libraries(CombustionEngineModel PRIVATE Vulkan::Vulkan glfw raylib engine_character)
    target_compile_definitions(CombustionEngineModel PRIVATE ENGINE_VULKAN_VIEW
        ENGINE_CHARACTER_MODEL="${ENGINE_CHARACTER_MODEL}" ENGINE_AVATAR_DIR="${ENGINE_AVATAR_DIR}"
        ENGINE_SHADER_DIR="${engine_shader_dir}")
    add_custom_command(TARGET CombustionEngineModel POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E make_directory
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/650"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/950"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/1250"
        VERBATIM)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(fuel_composition_tests tests/fuel_composition_tests.cpp)
    if(MSVC)
        target_compile_options(fuel_composition_tests PRIVATE /bigobj)
    endif()
    target_include_directories(fuel_composition_tests PRIVATE src)
    target_link_libraries(fuel_composition_tests PRIVATE engine_audio engine_character)
    target_compile_definitions(fuel_composition_tests PRIVATE ENGINE_CHARACTER_MODEL="${ENGINE_CHARACTER_MODEL}")
    add_test(NAME fuel_composition COMMAND fuel_composition_tests)
    if(ENGINE_VULKAN_VIEW)
        add_executable(workshop_ui_tests tests/workshop_ui_tests.cpp)
        target_link_libraries(workshop_ui_tests PRIVATE engine_gui raylib)
        add_test(NAME workshop_ui COMMAND workshop_ui_tests)
    endif()
endif()
