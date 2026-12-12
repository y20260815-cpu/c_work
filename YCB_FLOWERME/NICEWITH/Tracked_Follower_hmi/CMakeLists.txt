cmake_minimum_required(VERSION 3.16)

# Workspace-level entry point for the ESP-IDF VS Code extension.
# Firmware sources and configuration remain in esp32p4_controller.
set(FIRMWARE_DIR "${CMAKE_CURRENT_LIST_DIR}/esp32p4_controller")
set(IDF_TARGET "esp32p4" CACHE STRING "ESP-IDF target" FORCE)
set(SDKCONFIG "${FIRMWARE_DIR}/sdkconfig")
set(SDKCONFIG_DEFAULTS "${FIRMWARE_DIR}/sdkconfig.defaults")
set(DEPENDENCIES_LOCK "${FIRMWARE_DIR}/dependencies.lock")

set(EXTRA_COMPONENT_DIRS
    "${FIRMWARE_DIR}/main"
    "${FIRMWARE_DIR}/components"
    "${FIRMWARE_DIR}/managed_components"
)

add_compile_options(
    -Wno-format
    -Wno-unused-variable
    -Wno-missing-field-initializers
    -Wno-ignored-qualifiers
    -Wno-cast-function-type
)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-deprecated-enum-enum-conversion")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32p4_controller VERSION 1.0.0)
