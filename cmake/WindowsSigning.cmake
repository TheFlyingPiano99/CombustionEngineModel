# This display name is independent of the repository, target and SignPath project slug.
set(ENGINE_WINDOWS_PRODUCT_NAME "Combustion Engine Model" CACHE STRING "Windows publisher-approved product name")
if(NOT ENGINE_WINDOWS_PRODUCT_NAME MATCHES "^[A-Za-z0-9][A-Za-z0-9 ._()+-]*$")
    message(FATAL_ERROR "Use a simple Windows product name without RC, NSIS or XML metacharacters")
endif()
foreach(part MAJOR MINOR PATCH)
    if(PROJECT_VERSION_${part} GREATER 65535)
        message(FATAL_ERROR "Windows version components must fit in 16 bits")
    endif()
endforeach()
set(windows_version "${PROJECT_VERSION}.0")
string(REPLACE "." "," windows_version_fields "${windows_version}")
enable_language(RC)
configure_file("${CMAKE_CURRENT_LIST_DIR}/WindowsVersion.rc.in" generated/WindowsVersion.rc @ONLY)
target_sources(${app} PRIVATE "${PROJECT_BINARY_DIR}/generated/WindowsVersion.rc")

# Use the same version resource on the application and the NSIS installer.
set(CPACK_NSIS_DISPLAY_NAME "${ENGINE_WINDOWS_PRODUCT_NAME}")
set(CPACK_NSIS_PACKAGE_NAME "${ENGINE_WINDOWS_PRODUCT_NAME}")
set(CPACK_NSIS_DEFINES "
VIProductVersion ${windows_version}
VIAddVersionKey /LANG=1033 'ProductName' '${ENGINE_WINDOWS_PRODUCT_NAME}'
VIAddVersionKey /LANG=1033 'ProductVersion' '${windows_version}'
VIAddVersionKey /LANG=1033 'FileVersion' '${windows_version}'
VIAddVersionKey /LANG=1033 'FileDescription' '${ENGINE_WINDOWS_PRODUCT_NAME} installer'
VIAddVersionKey /LANG=1033 'LegalCopyright' 'Copyright ${ENGINE_WINDOWS_PRODUCT_NAME} contributors'
")

# Only the two first-party binaries are submitted. Keep the approved XML in
# SignPath and pass the version, never the trusted product name, at runtime.
foreach(kind application installer)
    configure_file("${CMAKE_CURRENT_LIST_DIR}/SignPath.xml.in" "signpath/windows-${kind}.xml" @ONLY)
endforeach()
file(GENERATE OUTPUT "${PROJECT_BINARY_DIR}/signpath/$<CONFIG>.txt"
    CONTENT "$<TARGET_FILE:${app}>\n${ENGINE_WINDOWS_PRODUCT_NAME}\n${windows_version}\n")
