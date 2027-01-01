# Exercise the exact Runtime component used by CPack, outside the build tree layout.
cmake_minimum_required(VERSION 3.20)
string(RANDOM LENGTH 10 id)
set(root "${CMAKE_CURRENT_BINARY_DIR}/Testing/release-${id}")
set(stage "${root}/moved application")
file(MAKE_DIRECTORY "${root}/working")
execute_process(COMMAND "${CMAKE_COMMAND}" --install . --config "${config}"
    --component Runtime --prefix "${root}/original" COMMAND_ERROR_IS_FATAL ANY)
file(RENAME "${root}/original" "${stage}")
set(app "${stage}/${program}")
set(resources "${stage}/${data}")
foreach(file installation.md engines/inputs/jacobsen-ge12b.xml engines/v12.xml
             ui/dashboard.rml ui/dashboard.rcss ui/workshop.rcss licenses/RmlUi.txt licenses/glfw.txt licenses/stb.txt)
    if(NOT EXISTS "${resources}/${file}")
        message(FATAL_ERROR "Missing installed file ${file}")
    endif()
endforeach()
foreach(file assets/delivery/catalogue.xml assets/models/delivery-crate.fbx assets/sky/yale-v50.tsv assets/ambience/tires/dirt.wav shaders/forward_plus.comp.spv
             shaders/route_prism.vert.spv ui/routes.rml ui/routes.rcss ui/chrome.rml
             licenses/Clipper2.txt licenses/GeographicLib.txt
             assets/models/hangar.fbx assets/models/truck.fbx assets/models/launch.fbx
             assets/models/plants/palette.fbx licenses/ufbx.txt)
    if(NOT EXISTS "${resources}/${file}")
        message(FATAL_ERROR "Missing workshop resource ${file}")
    endif()
endforeach()
file(GLOB_RECURSE files RELATIVE "${stage}" "${stage}/*")
foreach(file IN LISTS files)
    if(file MATCHES "[.](cfg|sqlite|dyno|log|a|lib|pdb|hpp|cpp|o|cmake|pc)$|_tests[.]*")
        message(FATAL_ERROR "Unexpected installed file ${file}")
    endif()
endforeach()

set(ENV{ENGINE_CACHE_DIR} "${root}/custom cache")
set(ENV{HOME} "${root}/user")
set(ENV{XDG_CONFIG_HOME} "${root}/user/config")
set(ENV{XDG_DATA_HOME} "${root}/user/data")
set(ENV{APPDATA} "${root}/user/config")
set(ENV{LOCALAPPDATA} "${root}/user/data")
unset(ENV{ENGINE_UI_DIR})
execute_process(COMMAND "${app}" --check-install WORKING_DIRECTORY "${root}/working"
    OUTPUT_VARIABLE report COMMAND_ERROR_IS_FATAL ANY)
if(NOT report MATCHES "cache=.*custom cache" OR NOT report MATCHES "data=.*user" OR
   NOT report MATCHES "config=.*user" OR NOT report MATCHES "resources=.*moved application")
    message(FATAL_ERROR "Incorrect installed paths: ${report}")
endif()
# A nonempty but unreadable mesh must fail even when the build tree is intact.
set(mesh "${resources}/assets/models/hangar.fbx")
file(RENAME "${mesh}" "${root}/original.fbx")
file(WRITE "${mesh}" "invalid FBX")
execute_process(COMMAND "${app}" --check-install WORKING_DIRECTORY "${root}/working"
    ERROR_VARIABLE error RESULT_VARIABLE result)
if(result EQUAL 0 OR NOT error MATCHES "hangar[.]fbx")
    message(FATAL_ERROR "Invalid installed model went undetected: ${error}")
endif()
file(RENAME "${root}/original.fbx" "${mesh}")
set(required assets/delivery/catalogue.xml assets/models/delivery-crate.fbx engines/v12.xml ui/dashboard.rml ui/workshop.rcss
    ui/routes.rml ui/routes.rcss shaders/route_prism.vert.spv)
foreach(file IN LISTS required)
    file(RENAME "${resources}/${file}" "${root}/missing")
    execute_process(COMMAND "${app}" --check-install WORKING_DIRECTORY "${root}/working"
        ERROR_VARIABLE error RESULT_VARIABLE result)
    file(RENAME "${root}/missing" "${resources}/${file}")
    string(FIND "${error}" "${file}" index)
    if(result EQUAL 0 OR index EQUAL -1)
        message(FATAL_ERROR "Missing ${file} went undetected: ${error}")
    endif()
endforeach()
file(REMOVE_RECURSE "${root}")
