cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/esp-sdr-main/main"
    "${CMAKE_CURRENT_LIST_DIR}/esp-sdr-main/components"
)
set(ENV{IDF_COMPONENT_MANAGER} "0")
# Keep the existing C3 default when IDF_TARGET is not supplied, but allow the
# PlatformIO esp32/esp32s3 environments to select their own target profile.
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    if(DEFINED IDF_TARGET)
        set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/esp-sdr-main/sdkconfig.defaults.${IDF_TARGET}")
    else()
        set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/esp-sdr-main/sdkconfig.defaults.esp32c3")
    endif()
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(chiplessrc_pwm)
