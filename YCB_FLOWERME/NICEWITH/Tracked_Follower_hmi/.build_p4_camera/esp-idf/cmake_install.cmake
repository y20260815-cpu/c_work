# Install script for directory: C:/Users/admin/esp-idf-v5.5.3

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "C:/Program Files (x86)/esp32p4_controller")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "TRUE")
endif()

# Set path to fallback-tool for dependency-resolution.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "C:/Users/admin/.espressif/tools/riscv32-esp-elf/esp-14.2.0_20251107/riscv32-esp-elf/bin/riscv32-esp-elf-objdump.exe")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/riscv/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_gpio/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_pm/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/mbedtls/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/bootloader/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esptool_py/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/partition_table/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_app_format/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_bootloader_format/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/app_update/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_partition/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/efuse/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/bootloader_support/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_mm/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/spi_flash/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_system/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_common/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_rom/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/hal/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/log/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/heap/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/soc/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_security/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_hw_support/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/freertos/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/newlib/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/pthread/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/cxx/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_timer/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_gptimer/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_ringbuf/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_psram/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_uart/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/app_trace/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_event/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_phy/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_usb_serial_jtag/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_vfs_console/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/vfs/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/lwip/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_netif_stack/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_netif/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/nvs_flash/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/wpa_supplicant/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_coex/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_wifi/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_spi/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_gdbstub/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/bt/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/unity/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/cmock/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/console/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_pcnt/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_mcpwm/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_ana_cmpr/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_i2s/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/sdmmc/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_sdmmc/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_sdspi/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_sdio/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_dac/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_bitscrambler/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_rmt/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_tsens/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_sdm/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_i2c/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_ledc/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_parlio/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_twai/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/driver/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/http_parser/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp-tls/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_adc/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_isp/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_cam/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_jpeg/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_ppa/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_driver_touch_sens/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_eth/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_hal_ieee802154/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_hid/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/tcp_transport/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_http_client/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_http_server/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_https_ota/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_https_server/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_lcd/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/protobuf-c/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/protocomm/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/esp_local_ctrl/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espcoredump/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/wear_levelling/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/fatfs/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/idf_test/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/ieee802154/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/json/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/mqtt/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/nvs_sec_provider/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/openthread/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/rt/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/spiffs/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/ulp/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/usb/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/wifi_provisioning/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_codec_dev/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/lvgl__lvgl/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_lvgl_port/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__cmake_utilities/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_lcd_ek79007/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_lcd_ili9881c/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_lcd_jd9165/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_lcd_lt8912b/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_lcd_touch/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_lcd_touch_gt911/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp32_p4_function_ev_board/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/ycb_lcd/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/buzzer/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_hosted/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_serial_slave_link/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__eppp_link/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__wifi_remote_over_eppp/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_wifi_remote/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_sccb_intf/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_cam_sensor/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_h264/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_ipa/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/espressif__esp_video/cmake_install.cmake")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("C:/c_work/YCB_FLOWERME/NICEWITH/Tracked_Follower_hmi/.build_p4_camera/esp-idf/main/cmake_install.cmake")
endif()

