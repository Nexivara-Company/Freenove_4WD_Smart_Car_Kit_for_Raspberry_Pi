# Pico 2 W firmware: FreeRTOS + micro-ROS over USB serial.
#
# Needs three checkouts (see README.md):
#   PICO_SDK_PATH            Raspberry Pi Pico SDK >= 2.1
#   FREERTOS_KERNEL_PATH     raspberrypi/FreeRTOS-Kernel (has the RP2350 port)
#   MICROROS_LIB_PATH        a libmicroros built for Cortex-M33 WITH mecanum_interfaces
#                            (folder holding libmicroros.a and include/)

cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2_w CACHE STRING "Board type")
set(PICO_PLATFORM rp2350-arm-s CACHE STRING "Platform")

if(NOT DEFINED ENV{PICO_SDK_PATH})
  message(FATAL_ERROR "Set PICO_SDK_PATH")
endif()
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

if(NOT FREERTOS_KERNEL_PATH)
  set(FREERTOS_KERNEL_PATH $ENV{FREERTOS_KERNEL_PATH})
endif()
set(_rtos_port ${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2350_ARM_NTZ)
if(NOT EXISTS ${_rtos_port}/FreeRTOS_Kernel_import.cmake)
  # Upstream FreeRTOS-Kernel keeps it under Community-Supported-Ports.
  set(_rtos_port ${FREERTOS_KERNEL_PATH}/portable/ThirdParty/Community-Supported-Ports/GCC/RP2350_ARM_NTZ)
endif()
include(${_rtos_port}/FreeRTOS_Kernel_import.cmake)

project(mcu_firmware C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

if(NOT MICROROS_LIB_PATH)
  set(MICROROS_LIB_PATH $ENV{MICROROS_LIB_PATH})
endif()
if(NOT EXISTS ${MICROROS_LIB_PATH}/libmicroros.a)
  message(FATAL_ERROR "MICROROS_LIB_PATH must hold libmicroros.a (built for cortex-m33 with mecanum_interfaces)")
endif()
add_library(microros STATIC IMPORTED)
set_target_properties(microros PROPERTIES IMPORTED_LOCATION ${MICROROS_LIB_PATH}/libmicroros.a)

add_executable(mcu_firmware
  src/main.c
  src/tasks.c
  src/ros_task.c
  src/hw.c
  src/pca9685.c
  src/usb_transport.c
)

target_include_directories(mcu_firmware PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}/include
  ${CMAKE_CURRENT_LIST_DIR}/src
  ${MICROROS_LIB_PATH}/include
)

target_compile_definitions(mcu_firmware PRIVATE
  PICO_USE_MALLOC_MUTEX=1
  PICO_STDIO_ENABLE_CRLF_SUPPORT=0   # raw bytes on USB: micro-ROS framing
  PICO_STDIO_DEFAULT_CRLF=0
)
target_compile_options(mcu_firmware PRIVATE -Wall -Wextra -ffunction-sections -fdata-sections)

target_link_libraries(mcu_firmware
  pico_stdlib
  hardware_i2c
  hardware_adc
  hardware_watchdog
  FreeRTOS-Kernel
  FreeRTOS-Kernel-Heap4
  microros
)

pico_enable_stdio_usb(mcu_firmware 1)
pico_enable_stdio_uart(mcu_firmware 0)
pico_add_extra_outputs(mcu_firmware)   # mcu_firmware.uf2
