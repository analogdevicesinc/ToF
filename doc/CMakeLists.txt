cmake_minimum_required(VERSION 3.14)
project(evalkit-doc LANGUAGES NONE)

find_program(DOXYGEN_PATH doxygen)
if (NOT DOXYGEN_PATH)
    message(FATAL_ERROR "doxygen not found!")
endif()

######################### This script variables ###############################
set(SOURCES_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../libaditof/sdk/include/aditof)
set(DOXY_WORKING_DIR ${CMAKE_CURRENT_BINARY_DIR}/doxygen_doc)
set(DOCTOOLS_ASSETS_DIR ${CMAKE_CURRENT_BINARY_DIR}/doctools-assets)

include(FetchContent)
FetchContent_Declare(doxygen_awesome_css
    GIT_REPOSITORY https://github.com/jothepro/doxygen-awesome-css.git
    GIT_TAG 46483f1e5a70ffb9ecd3b82d0a1cd1b24edf13da
)
FetchContent_MakeAvailable(doxygen_awesome_css)
set(AWESOME_DOXYGEN_BASE ${doxygen_awesome_css_SOURCE_DIR})

set(DOCTOOLS_STATIC_URL "https://analogdevicesinc.github.io/doctools/_static"
    CACHE STRING "Base URL of the doctools static assets")

function(fetch_doctools_asset asset)
    file(DOWNLOAD
        "${DOCTOOLS_STATIC_URL}/${asset}"
        "${DOCTOOLS_ASSETS_DIR}/${asset}"
        STATUS download_status
        TLS_VERIFY ON
    )
    list(GET download_status 0 download_code)
    if(NOT download_code EQUAL 0)
        list(GET download_status 1 download_error)
        message(FATAL_ERROR "Could not download asset ${asset}: ${download_error}")
    endif()
endfunction()

fetch_doctools_asset(doxygen/header.html.in)

set(DOCTOOLS_REPOSITORY ToF)
configure_file("${DOCTOOLS_ASSETS_DIR}/doxygen/header.html.in"
    "${DOXY_WORKING_DIR}/header.html" @ONLY
)

############################# Doc variables ###################################
set(PROJECT_NAME "Time-of-Flight-SDK")
set(DOCUMENTED_FILES "${SOURCES_DIR}/frame.h \\
                      ${SOURCES_DIR}/frame_definitions.h \\
                      ${SOURCES_DIR}/frame_operations.h \\
                      ${SOURCES_DIR}/camera.h \\
                      ${SOURCES_DIR}/camera_definitions.h \\
                      ${SOURCES_DIR}/system.h \\
                      ${SOURCES_DIR}/status_definitions.h \\
                      ${SOURCES_DIR}/connections.h \\
                      ${SOURCES_DIR}/depth_sensor_interface.h \\
                      ${SOURCES_DIR}/sensor_definitions.h \\
                      ${SOURCES_DIR}/sensor_enumerator_interface.h \\
                      ${SOURCES_DIR}/sensor_enumerator_factory.h \\
                      ${SOURCES_DIR}/adsd_errs.h \\
                      ${SOURCES_DIR}/frame_handler.h \\
                      ${CMAKE_CURRENT_SOURCE_DIR}/mainpage.dox
                      "
)

################# Generate Doxygen configuration file #########################
configure_file(
    sdk.doxy.in
    ${DOXY_WORKING_DIR}/sdk-api.doxy
)

################# Custom target to build Doxygen doc ##########################
add_custom_target(evalkit-doc
    COMMAND ${DOXYGEN_PATH} sdk-api.doxy
    COMMAND ${CMAKE_COMMAND} -E make_directory ${DOXY_WORKING_DIR}/html
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/img ${DOXY_WORKING_DIR}/html/img
    WORKING_DIRECTORY ${DOXY_WORKING_DIR}
)

############### Install the documentation in the system #######################
set(CMAKE_INSTALL_LIBDIR lib)
include(GNUInstallDirs)
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/doxygen_doc/html/ DESTINATION ${CMAKE_INSTALL_DOCDIR})
