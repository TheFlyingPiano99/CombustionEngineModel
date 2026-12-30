cmake_minimum_required(VERSION 3.20)
string(RANDOM LENGTH 12 id)
set(root "${CMAKE_CURRENT_BINARY_DIR}/Testing/upgrade-${id}")
set(stage "${root}/installed")
set(home "${root}/player")
file(MAKE_DIRECTORY "${home}" "${root}/working")
set(ENV{HOME} "${home}")
set(ENV{APPDATA} "${home}/roaming")
set(ENV{LOCALAPPDATA} "${home}/local")
set(ENV{XDG_CONFIG_HOME} "${home}/config")
set(ENV{XDG_DATA_HOME} "${home}/data")
set(ENV{ENGINE_CACHE_DIR} "${root}/custom cache")

function(install_runtime)
    execute_process(COMMAND "${CMAKE_COMMAND}" --install . --config "${config}"
        --component Runtime --prefix "${stage}" COMMAND_ERROR_IS_FATAL ANY)
endfunction()

function(player_data operation)
    execute_process(COMMAND "${helper}" "${operation}" "${home}" "${stage}/${data}/engines"
        WORKING_DIRECTORY "${root}/working" COMMAND_ERROR_IS_FATAL ANY)
endfunction()

# An earlier release can be supplied for a cross-version upgrade check.
if(DEFINED previous)
    file(COPY "${previous}/" DESTINATION "${stage}")
else()
    install_runtime()
endif()
player_data(save)
file(WRITE "$ENV{ENGINE_CACHE_DIR}/test.log" "disposable")
file(RENAME "${stage}" "${root}/old")
install_runtime()
file(REMOVE_RECURSE "${root}/old" "$ENV{ENGINE_CACHE_DIR}")
execute_process(COMMAND "${stage}/${program}" --check-install
    WORKING_DIRECTORY "${root}/working" COMMAND_ERROR_IS_FATAL ANY)
player_data(verify)
file(REMOVE_RECURSE "${root}")
