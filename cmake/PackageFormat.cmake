# CPack loads this once per generator. Archives unpack into a single portable tree.
if(CPACK_GENERATOR MATCHES "^(DEB|RPM)$")
    set(CPACK_PACKAGING_INSTALL_PREFIX "/usr")
elseif(CPACK_GENERATOR STREQUAL "productbuild")
    set(CPACK_PACKAGING_INSTALL_PREFIX "/Applications")
else()
    set(CPACK_PACKAGING_INSTALL_PREFIX "/")
endif()
