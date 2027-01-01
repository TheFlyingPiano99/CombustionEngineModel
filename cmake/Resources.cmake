if(APPLE)
    set(simulator_install_data "${ENGINE_GAME_TITLE}.app/Contents/Resources")
else()
    set(simulator_install_data "share/${game_target}")
endif()

# Use the same relative paths for development, installation and CPack. Use
# individual install rules so a dirty build tree cannot leak into a package.
function(simulator_resource base relative)
    get_filename_component(folder "${relative}" DIRECTORY)
    configure_file("${base}/${relative}" "${simulator_data}/${relative}" COPYONLY)
    install(FILES "${base}/${relative}" DESTINATION "${simulator_install_data}/${folder}" COMPONENT Runtime)
    set(simulator_files ${simulator_files} "${relative}" PARENT_SCOPE)
endfunction()

# Load RmlUi documents relative to the runtime resource root.
set(interface_files workshop.rcss dialog.rml dashboard.rml dashboard.rcss console.rml console.rcss
    electric.rml electric.rcss desk.rml desk.rcss propeller.rml propeller.rcss
    assembly.rml assembly.rcss bay.rml chrome.rml chrome.rcss
    dialogue.rml dialogue.rcss paper.rml radio.rml radio.rcss routes.rml routes.rcss
    search.rml search.rcss vehicle.rml vehicle.rcss)
foreach(file IN LISTS interface_files)
    simulator_resource("${PROJECT_SOURCE_DIR}/assets" "ui/${file}")
endforeach()

# Only ship stock designs. --check-install also loads every name in stockNames.
set(stock 170v allison-v1710-f3r balilla canal-launch continental-r975-c4 danube-t4
    ford-gaa jacobsen-ge12b om352 packard-v1650-7 seven two-stroke v12 v8)
file(GLOB companions CONFIGURE_DEPENDS RELATIVE "${PROJECT_SOURCE_DIR}" engines/inputs/*.xml)
foreach(name IN LISTS stock)
    simulator_resource("${PROJECT_SOURCE_DIR}" "engines/${name}.xml")
    if("engines/inputs/${name}.xml" IN_LIST companions)
        simulator_resource("${PROJECT_SOURCE_DIR}" "engines/inputs/${name}.xml")
    endif()
endforeach()

set(assets assets/railway/services.xml assets/railway/live.xml assets/delivery/catalogue.xml assets/map/NotoSans-SemiBold.ttf assets/map/regions.txt assets/map/OFL.txt
    assets/book/CrimsonText-Regular.ttf assets/book/OFL.txt assets/sky/lroc_color_2k.jpg
    assets/sky/yale-v50.tsv assets/ambience/README.md assets/ambience/harbor.mp3
    assets/ambience/metalshop.mp3 assets/ambience/winch-motor.wav assets/ambience/winch-snap.wav)
foreach(sound asphalt concrete dirt grass gravel mud rail skid slide water wet)
    list(APPEND assets "assets/ambience/tires/${sound}.wav")
endforeach()
file(GLOB_RECURSE models CONFIGURE_DEPENDS RELATIVE "${PROJECT_SOURCE_DIR}" assets/models/*)
foreach(model IN LISTS models)
    if(IS_SYMLINK "${PROJECT_SOURCE_DIR}/${model}" OR model MATCHES "/[.]")
        continue()
    endif()
    string(TOLOWER "${model}" lower)
    if(lower MATCHES "[.](fbx|glb|gltf|bin|obj|mtl|png|jpe?g|tga|dds|ktx2|webp)$" OR
       lower MATCHES "/(license|credits|copying)([.](md|txt))?$")
        list(APPEND assets "${model}")
    endif()
endforeach()
foreach(asset IN LISTS assets)
    simulator_resource("${PROJECT_SOURCE_DIR}" "${asset}")
endforeach()
foreach(model IN LISTS simulator_models)
    file(RELATIVE_PATH relative "${PROJECT_BINARY_DIR}" "${model}")
    simulator_resource("${PROJECT_BINARY_DIR}" "${relative}")
endforeach()
install(FILES ${simulator_shaders} DESTINATION "${simulator_install_data}/shaders" COMPONENT Runtime)
foreach(shader IN LISTS simulator_shaders)
    file(RELATIVE_PATH relative "${simulator_data}" "${shader}")
    list(APPEND simulator_files "${relative}")
endforeach()

# Compile the expected paths into --check-install, independent of the installed tree.
list(SORT simulator_files)
set(manifest "")
foreach(relative IN LISTS simulator_files)
    string(APPEND manifest "R\"file(${relative})file\",\n")
endforeach()
file(GENERATE OUTPUT "${PROJECT_BINARY_DIR}/generated/runtime_files.inc" CONTENT "${manifest}")
target_sources(${game_target} PRIVATE src/app/check_install.cpp)
set_property(SOURCE src/app/check_install.cpp APPEND PROPERTY INCLUDE_DIRECTORIES "${PROJECT_BINARY_DIR}/generated")
