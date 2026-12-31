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
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        # EngineAudioSynthesis publishes multi-word atomic snapshots.
        target_link_libraries(engine_audio PUBLIC atomic)
    endif()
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
    target_compile_definitions(raylib PRIVATE SUPPORT_FILEFORMAT_JPG=1)
endif()
# Both UI targets use the workshop stencil font and untextured triangles.
include(FetchContent)
function(engine_rmlui)
    set(BUILD_SHARED_LIBS OFF)
    set(RMLUI_FONT_ENGINE "none" CACHE STRING "Use the workshop font interface")
    FetchContent_Declare(rmlui
        URL https://codeload.github.com/mikke89/RmlUi/tar.gz/refs/tags/6.1
        URL_HASH SHA256=b6088bf31858d31bfe657caecf49fd12d5a34f9a37fa1c3061757410c4eb0089
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(rmlui)
endfunction()
engine_rmlui()
add_library(engine_gui STATIC src/ui/rml_document.cpp src/ui/gui.cpp src/common/frame_monitor.cpp)
target_include_directories(engine_gui PUBLIC src)
target_link_libraries(engine_gui PRIVATE raylib RmlUi::Core)
target_compile_definitions(engine_gui PRIVATE ENGINE_UI_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets/ui")

# The engineer on the test stand: a VRM 1.0 anime character (pixiv's VRM1_Constraint_Twist_Sample, VRM Public
# License 1.0, redistribution and modification allowed) downloaded at configure time, with her skeleton, spring
# bones and expressions animated on the CPU. Without the file the 3D view falls back to a procedural engineer.
include(FetchContent)
FetchContent_Declare(nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(nlohmann_json)
add_library(route_polygons STATIC third_party/clipper2/src/clipper.engine.cpp
    third_party/clipper2/src/clipper.triangulation.cpp)
target_include_directories(route_polygons SYSTEM PUBLIC third_party/clipper2/include)
add_library(route_placement STATIC src/world/route_sources.cpp src/world/route_ground.cpp
    src/world/route_curve.cpp src/world/route_spans.cpp src/world/route_contacts.cpp
    src/world/route_plan.cpp src/world/route_surface.cpp)
target_include_directories(route_placement PUBLIC src)
target_link_libraries(route_placement PRIVATE nlohmann_json::nlohmann_json route_polygons)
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

include(FetchContent)
# Only consume the headers/sources, without adding the dependencies' examples or test targets.
function(engine_dependency name repo version hash)
    FetchContent_Declare(${name} URL https://codeload.github.com/${repo}/tar.gz/refs/tags/${version}
        URL_HASH SHA256=${hash} DOWNLOAD_EXTRACT_TIMESTAMP TRUE SOURCE_SUBDIR engine_unused)
    FetchContent_MakeAvailable(${name})
    set(${name}_SOURCE_DIR "${${name}_SOURCE_DIR}" PARENT_SCOPE)
endfunction()
engine_dependency(pfr boostorg/pfr boost-1.88.0 56104541553DDDB94079F66376A38B965CB2D9FC3E3B15FC0EA0FBFDFC56A6E6)
engine_dependency(magic_enum Neargye/magic_enum v0.9.7 B403D3DAD4EF542FDC3024FA37D3A6CEDB4AD33C72E31B6D9BAB89DCAF69EDF7)
engine_dependency(pugixml zeux/pugixml v1.15 B39647064D9E28297A34278BFB897092BF33B7C487906DDFC094C9E8868BDDCB)
if(NOT WIN32)
    engine_dependency(pfd samhocevar/portable-file-dialogs 0.1.0 DB57F02A45B169613C41D1FB94EDAB5F03020CC5CDC5033F538C08B4982CD5D4)
endif()
add_library(engine_document STATIC src/editor/engine_xml.cpp src/editor/engine_document.cpp
    src/editor/engine_dialog.cpp)
add_library(engine_xml STATIC "${pugixml_SOURCE_DIR}/src/pugixml.cpp")
target_include_directories(engine_xml PUBLIC "${pugixml_SOURCE_DIR}/src")
target_link_libraries(engine_document PRIVATE engine_xml)
# Keep AVX instructions out of startup, CPU detection and the scalar solver.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|amd64|x86_64)$" AND
   (MSVC OR CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang") AND NOT CMAKE_OSX_ARCHITECTURES AND
   NOT CMAKE_GENERATOR_PLATFORM MATCHES "ARM|Win32")
    target_sources(engine_document PRIVATE src/gas/state_batch.cpp)
    target_compile_definitions(engine_document PUBLIC CYCLE_AVX_RECOVERY)
    if(MSVC)
        set_source_files_properties(src/gas/state_batch.cpp PROPERTIES COMPILE_OPTIONS "/arch:AVX;/fp:precise")
    else()
        set_source_files_properties(src/gas/state_batch.cpp PROPERTIES COMPILE_OPTIONS "-mavx;-ffp-contract=off")
    endif()
endif()
target_include_directories(engine_document PUBLIC src PRIVATE "${pfr_SOURCE_DIR}/include"
    "${magic_enum_SOURCE_DIR}/include" "${pfd_SOURCE_DIR}")
if(MSVC)
    target_compile_options(engine_document PRIVATE /bigobj)
endif()
if(WIN32)
    target_link_libraries(engine_document PRIVATE comdlg32 ole32 shell32)
endif()

add_executable(CombustionEngineModel src/app/main.cpp)
if(MSVC)
    target_compile_options(CombustionEngineModel PRIVATE /bigobj)
endif()
target_link_libraries(CombustionEngineModel PRIVATE engine_document)
# XML-only changes must reach the workshop even when no executable is relinked.
file(GLOB engine_drawings CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/engines/*.xml")
add_custom_target(engine_drawings
    COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:CombustionEngineModel>/engines"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different ${engine_drawings}
            "$<TARGET_FILE_DIR:CombustionEngineModel>/engines"
    SOURCES ${engine_drawings} VERBATIM)
file(GLOB engine_ui_files CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/assets/ui/*.rml"
                                         "${CMAKE_CURRENT_SOURCE_DIR}/assets/ui/*.rcss")
add_custom_target(engine_ui_assets
    COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:CombustionEngineModel>/ui"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different ${engine_ui_files} "$<TARGET_FILE_DIR:CombustionEngineModel>/ui"
    SOURCES ${engine_ui_files} VERBATIM)
add_dependencies(CombustionEngineModel engine_drawings engine_ui_assets)
target_include_directories(CombustionEngineModel PRIVATE src)
target_link_libraries(CombustionEngineModel PRIVATE engine_audio engine_gui)

option(ENGINE_ROUTE_LEAN_CACHE "Cache only route layer outputs and omit intermediate F8 views" ON)
option(ENGINE_VULKAN_VIEW "Build the fullscreen Vulkan workshop" ON)
if(ENGINE_VULKAN_VIEW)
    find_package(Vulkan REQUIRED)
    find_program(ENGINE_GLSLC glslc HINTS "$ENV{VULKAN_SDK}/Bin" REQUIRED)
    if(NOT TARGET glfw)
        find_package(glfw3 3.3 REQUIRED)
    endif()
    set(engine_shader_dir "${CMAKE_CURRENT_BINARY_DIR}/engine_shaders")
    file(MAKE_DIRECTORY "${engine_shader_dir}")
    configure_file(assets/map/NotoSans-SemiBold.ttf "${engine_shader_dir}/NotoSans-SemiBold.ttf" COPYONLY)
    configure_file(assets/book/CrimsonText-Regular.ttf "${engine_shader_dir}/CrimsonText-Regular.ttf" COPYONLY)
    configure_file(assets/book/OFL.txt "${engine_shader_dir}/CrimsonText-OFL.txt" COPYONLY)
    configure_file(assets/map/regions.txt "${engine_shader_dir}/regions.txt" COPYONLY)
    target_sources(engine_gui PRIVATE src/ui/navigation_map.cpp src/ui/place_search.cpp src/ui/bible.cpp)
    target_link_libraries(engine_gui PRIVATE nlohmann_json::nlohmann_json)
    target_compile_definitions(engine_gui PRIVATE MAP_DATA_DIR="${engine_shader_dir}")
    foreach(name IN ITEMS engine_scene.vert scenery.vert plant_shadow.frag engine_scene.frag xray_glass.frag character.vert character.frag
                          character_outline.vert character_outline.frag dust.frag fullscreen.vert motion_blur.frag
                          propeller_blur.vert propeller_blur.frag workshop_ui.vert workshop_ui.frag
                          inventory.vert inventory.frag forward_plus.comp)
        set(source "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/${name}")
        set(shader "${engine_shader_dir}/${name}.spv")
        add_custom_command(OUTPUT "${shader}" COMMAND "${ENGINE_GLSLC}" "${source}" -o "${shader}"
                           DEPENDS "${source}" "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/lighting.glsl"
                                   "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/plant_samples.glsl" VERBATIM)
        list(APPEND engine_shaders "${shader}")
    endforeach()
    foreach(name IN ITEMS yale-v50.tsv lroc_color_2k.jpg)
        configure_file("${CMAKE_CURRENT_SOURCE_DIR}/assets/sky/${name}" "${engine_shader_dir}/${name}" COPYONLY)
    endforeach()
    set(route_prism_shader "${engine_shader_dir}/route_prism.vert.spv")
    add_custom_command(OUTPUT "${route_prism_shader}"
        COMMAND "${ENGINE_GLSLC}" -DROUTE_PRISM=1 "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/engine_scene.vert" -o "${route_prism_shader}"
        DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/engine_scene.vert" VERBATIM)
    add_custom_target(engine_view_shaders DEPENDS ${engine_shaders} "${route_prism_shader}")
    add_dependencies(CombustionEngineModel engine_view_shaders)
    engine_dependency(dr_libs mackron/dr_libs mp3-0.7.4 6AC1DFCE1FEFD67EAC604B685D2A3AB70D807A0B686A4B450284464F1DDBA8FE)
    add_library(radio_stream STATIC src/audio/radio_http.cpp src/audio/radio_stations.cpp src/audio/radio_stream.cpp)
    target_include_directories(radio_stream PUBLIC src PRIVATE "${dr_libs_SOURCE_DIR}")
    target_link_libraries(radio_stream PRIVATE engine_xml)
    if(WIN32)
        target_link_libraries(radio_stream PRIVATE winhttp)
    else()
        find_package(CURL REQUIRED)
        target_link_libraries(radio_stream PRIVATE CURL::libcurl)
    endif()
    target_link_libraries(CombustionEngineModel PRIVATE radio_stream)
    engine_dependency(ufbx ufbx/ufbx v0.20.0 108FDE070DC7C1471AD5A08890804CF92C84DE7415CBB12D21F4CEAAA13A14CC)
    add_library(engine_fbx STATIC src/render/fbx_model.cpp "${ufbx_SOURCE_DIR}/ufbx.c")
    target_include_directories(engine_fbx PUBLIC src PRIVATE "${ufbx_SOURCE_DIR}")
    target_link_libraries(engine_fbx PUBLIC raylib)
    target_compile_definitions(engine_fbx PRIVATE ENGINE_MODEL_DIR="${CMAKE_CURRENT_BINARY_DIR}/assets/models")
    file(GLOB_RECURSE engine_models CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/assets/models/*.fbx")
    foreach(model IN LISTS engine_models)
        file(RELATIVE_PATH relative "${CMAKE_CURRENT_SOURCE_DIR}" "${model}")
        configure_file("${model}" "${CMAKE_CURRENT_BINARY_DIR}/${relative}" COPYONLY)
    endforeach()
    target_link_libraries(engine_gui PUBLIC engine_fbx)
    engine_dependency(geodesic geographiclib/geographiclib-c v2.2 801CAB95F6E326BBFE4AFAB0FC3D4B84EE6DCC4997E483EE125C27AA0864E506)
    add_library(world_geodesic STATIC "${geodesic_SOURCE_DIR}/src/geodesic.c")
    target_include_directories(world_geodesic PUBLIC "${geodesic_SOURCE_DIR}/src")
    configure_file("${geodesic_SOURCE_DIR}/LICENSE.txt" "${CMAKE_CURRENT_BINARY_DIR}/GeographicLib-LICENSE.txt" COPYONLY)
    add_library(engine_scene STATIC src/render/engine_scene.cpp src/render/route_capture.cpp src/render/route_preload_worker.cpp
        src/workshop/fishing_boat.cpp src/world/terrain_cache.cpp)
    if(WIN32)
        target_link_libraries(engine_scene PRIVATE winsqlite3)
    else()
        find_package(SQLite3 REQUIRED)
        target_link_libraries(engine_scene PRIVATE SQLite::SQLite3)
    endif()
    target_sources(engine_scene PRIVATE src/world/water_flow.cpp)
    if(ENGINE_ROUTE_LEAN_CACHE)
        target_compile_definitions(engine_scene PUBLIC ENGINE_ROUTE_LEAN_CACHE=1)
    endif()
    target_link_libraries(engine_scene PUBLIC engine_fbx world_geodesic engine_character raylib engine_document route_placement
        PRIVATE nlohmann_json::nlohmann_json engine_gui)
    target_compile_definitions(engine_scene PRIVATE ENGINE_CHARACTER_MODEL="${ENGINE_CHARACTER_MODEL}")
    option(ENGINE_MODEL_EXPORTER "Build the offline stock model exporter" OFF)
    if(ENGINE_MODEL_EXPORTER)
        find_package(ZLIB REQUIRED)
        add_executable(export_models tools/models/export_models.cpp tools/models/fbx_writer.cpp tools/models/inventory.cpp)
        target_link_libraries(export_models PRIVATE engine_scene ZLIB::ZLIB)
    endif()
    target_sources(CombustionEngineModel PRIVATE src/render/vulkan_engine_view.cpp src/audio/workshop_radio.cpp)
    target_sources(engine_gui PRIVATE src/ui/workshop_ui.cpp src/ui/radio.cpp)
    target_compile_definitions(engine_gui PUBLIC ENGINE_VULKAN_VIEW)
    target_link_libraries(CombustionEngineModel PRIVATE Vulkan::Vulkan glfw engine_scene)
    target_compile_definitions(CombustionEngineModel PRIVATE ENGINE_VULKAN_VIEW
        ENGINE_CHARACTER_MODEL="${ENGINE_CHARACTER_MODEL}" ENGINE_AVATAR_DIR="${ENGINE_AVATAR_DIR}"
        ENGINE_SHADER_DIR="${engine_shader_dir}")
    add_custom_command(TARGET CombustionEngineModel POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:CombustionEngineModel>/ambience"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/assets/ambience/harbor.mp3"
            "${CMAKE_CURRENT_SOURCE_DIR}/assets/ambience/metalshop.mp3"
            "${CMAKE_CURRENT_SOURCE_DIR}/assets/ambience/winch-motor.wav"
            "${CMAKE_CURRENT_SOURCE_DIR}/assets/ambience/winch-snap.wav"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/ambience"
        COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "${CMAKE_CURRENT_SOURCE_DIR}/assets/ambience/tires"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/ambience/tires"
        COMMAND "${CMAKE_COMMAND}" -E make_directory
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/650"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/950"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/1250"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/88100"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/97500"
            "$<TARGET_FILE_DIR:CombustionEngineModel>/music/104300"
        VERBATIM)
endif()

include(CTest)
if(BUILD_TESTING AND ENGINE_VULKAN_VIEW AND ENGINE_ROUTE_PREVIEW)
    # Interactive diagnostics and deterministic daylight fixtures.
    target_compile_definitions(engine_scene PUBLIC ENGINE_ROUTE_PREVIEW)
    target_sources(CombustionEngineModel PRIVATE tests/road_placement/daylight.cpp)
endif()
if(BUILD_TESTING)
    add_executable(road_placement_tests tests/road_placement_tests.cpp tests/route_source_tests.cpp
        tests/route_curve_tests.cpp tests/route_plan_tests.cpp)
    target_link_libraries(road_placement_tests PRIVATE route_placement)
    add_test(NAME road_placement COMMAND road_placement_tests "${CMAKE_CURRENT_SOURCE_DIR}/tests/road_placement")
    set_tests_properties(road_placement PROPERTIES LABELS "offline")
    find_package(Threads REQUIRED)
    add_executable(live_continuity_tests tests/live_continuity_tests.cpp)
    target_include_directories(live_continuity_tests PRIVATE src)
    target_link_libraries(live_continuity_tests PRIVATE Threads::Threads)
    add_test(NAME live_continuity COMMAND live_continuity_tests)
    add_executable(engine_document_tests tests/engine_document_tests.cpp)
    target_link_libraries(engine_document_tests PRIVATE engine_document engine_audio)
    add_test(NAME engine_document COMMAND engine_document_tests "${CMAKE_CURRENT_SOURCE_DIR}/engines")
    add_executable(engine_replay_tests tests/engine_replay_tests.cpp)
    target_link_libraries(engine_replay_tests PRIVATE engine_document engine_audio)
    add_test(NAME engine_replay COMMAND engine_replay_tests "${CMAKE_CURRENT_SOURCE_DIR}/engines")
    add_executable(naca_observations EXCLUDE_FROM_ALL tests/naca_observations.cpp)
    target_link_libraries(naca_observations PRIVATE engine_document engine_audio)
    add_executable(fuel_composition_tests tests/fuel_composition_tests.cpp)
    add_executable(stand_cost EXCLUDE_FROM_ALL tests/stand_cost.cpp)
    target_include_directories(stand_cost PRIVATE src)
    target_link_libraries(stand_cost PRIVATE engine_document engine_audio)
    if(MSVC)
        target_compile_options(fuel_composition_tests PRIVATE /bigobj)
    endif()
    target_include_directories(fuel_composition_tests PRIVATE src)
    target_link_libraries(fuel_composition_tests PRIVATE engine_document engine_audio engine_character)
    target_compile_definitions(fuel_composition_tests PRIVATE ENGINE_DESIGN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/engines")
    target_compile_definitions(fuel_composition_tests PRIVATE ENGINE_CHARACTER_MODEL="${ENGINE_CHARACTER_MODEL}")
    add_test(NAME fuel_composition COMMAND fuel_composition_tests)
    if(ENGINE_VULKAN_VIEW)
        add_executable(fbx_model_tests tests/fbx_model_tests.cpp)
        target_link_libraries(fbx_model_tests PRIVATE engine_fbx)
        add_test(NAME fbx_models COMMAND fbx_model_tests "${CMAKE_CURRENT_SOURCE_DIR}/tests/data/edited-mesh.fbx")
        if(TARGET export_models)
            add_test(NAME fbx_roundtrip COMMAND export_models "${CMAKE_CURRENT_BINARY_DIR}/fbx-roundtrip")
        endif()
        add_executable(forward_plus_tests tests/forward_plus_tests.cpp)
        target_include_directories(forward_plus_tests PRIVATE src)
        target_link_libraries(forward_plus_tests PRIVATE Vulkan::Vulkan raylib)
        add_dependencies(forward_plus_tests engine_view_shaders)
        add_test(NAME forward_plus COMMAND forward_plus_tests "${engine_shader_dir}/forward_plus.comp.spv")
        set_tests_properties(forward_plus PROPERTIES SKIP_RETURN_CODE 77)
        add_executable(engine_scene_tests tests/engine_scene_tests.cpp)
        add_executable(route_ground_tests tests/route_ground_tests.cpp)
        target_link_libraries(route_ground_tests PRIVATE engine_scene engine_gui)
        add_test(NAME route_ground COMMAND route_ground_tests)
        set_tests_properties(route_ground PROPERTIES LABELS "offline")
        add_executable(route_release_tests tests/route_release_tests.cpp)
        target_link_libraries(route_release_tests PRIVATE engine_scene engine_gui)
        add_test(NAME route_release COMMAND route_release_tests "${CMAKE_CURRENT_SOURCE_DIR}/tests/road_placement")
        set_tests_properties(route_release PROPERTIES LABELS "offline")
        add_executable(terrain_cache_tests tests/terrain_cache_tests.cpp)
        target_link_libraries(terrain_cache_tests PRIVATE engine_scene)
        add_test(NAME terrain_cache COMMAND terrain_cache_tests)
        add_executable(boat_tests tests/boat_tests.cpp)
        target_link_libraries(boat_tests PRIVATE engine_scene)
        add_test(NAME boat COMMAND boat_tests "${CMAKE_CURRENT_SOURCE_DIR}/engines/canal-launch.xml")
        target_link_libraries(engine_scene_tests PRIVATE engine_scene engine_document engine_audio)
        add_test(NAME engine_scene COMMAND engine_scene_tests "${CMAKE_CURRENT_SOURCE_DIR}/engines")
        add_executable(workshop_ui_tests tests/workshop_ui_tests.cpp)
        target_link_libraries(workshop_ui_tests PRIVATE engine_gui raylib)
        target_compile_definitions(workshop_ui_tests PRIVATE ENGINE_SKY_DIR="${engine_shader_dir}")
        add_test(NAME workshop_ui COMMAND workshop_ui_tests)
        add_executable(rml_ui_tests tests/rml_ui_tests.cpp)
        target_link_libraries(rml_ui_tests PRIVATE engine_gui raylib)
        add_test(NAME rml_ui COMMAND rml_ui_tests)
        add_executable(bible_tests tests/bible_tests.cpp)
        target_link_libraries(bible_tests PRIVATE engine_gui raylib)
        add_test(NAME bible COMMAND bible_tests)
        add_executable(radio_stream_tests tests/radio_stream_tests.cpp)
        target_link_libraries(radio_stream_tests PRIVATE radio_stream)
        add_test(NAME radio_stream COMMAND radio_stream_tests "${CMAKE_CURRENT_SOURCE_DIR}/assets/ambience/harbor.mp3")
    endif()
endif()
