cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/esp-sdr-main/main"
    "${CMAKE_CURRENT_LIST_DIR}/esp-sdr-main/components"
)
set(ENV{IDF_COMPONENT_MANAGER} "0")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/esp-sdr-main/sdkconfig.defaults.esp32c3")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(chiplessrc_pwm)
