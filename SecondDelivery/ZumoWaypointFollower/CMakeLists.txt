# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# =================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)
project(ZumoWaypointFollower C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# FreeRTOS SMP (submódulo FreeRTOS-Kernel en la raíz del repo; port RP2040)
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/../../FreeRTOS-Kernel)
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)

# Add executable. Default name is the project name, version 0.1

add_executable(ZumoWaypointFollower main.c comm.c lp_can.c follower.c goto_wp.c obstacle.c waypoints.c
        ../common/mcp2515.c ../common/rtos_stats.c)

# Todo el programa corre desde RAM (ver el comentario al inicio de main.c).
pico_set_binary_type(ZumoWaypointFollower copy_to_ram)

# Librería de Pololu (motores y botones del Zumo)
add_subdirectory(../../zumo-2040-robot/c/pololu_zumo_2040_robot pololu_zumo_2040_robot)

pico_set_program_name(ZumoWaypointFollower "ZumoWaypointFollower")
pico_set_program_version(ZumoWaypointFollower "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(ZumoWaypointFollower 0)
pico_enable_stdio_usb(ZumoWaypointFollower 1)

# Add the standard library to the build
target_link_libraries(ZumoWaypointFollower
        pico_stdlib
        hardware_spi
        hardware_pwm
        FreeRTOS-Kernel-Heap4
        pololu_zumo_2040_robot)

# Add the standard include files to the build
target_include_directories(ZumoWaypointFollower PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/../common
)
target_compile_options(ZumoWaypointFollower PRIVATE -Wall -Wextra)
pico_add_extra_outputs(ZumoWaypointFollower)
