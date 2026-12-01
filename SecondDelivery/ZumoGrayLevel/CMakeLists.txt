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
project(ZumoGrayLevel C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# alpha.c y claro.c son los mismos que prueba la PC (../alpha y ../claro, make test).
# mcp2515.c y lp_can.c (pose de la cámara por CAN) son los mismos de ZumoWaypointFollower.
add_executable(ZumoGrayLevel main.c reflectance.c ../alpha/alpha.c ../claro/claro.c
        ../common/mcp2515.c ../ZumoWaypointFollower/lp_can.c)

# Librería de Pololu (botones, LED amarillo y motores)
add_subdirectory(../../zumo-2040-robot/c/pololu_zumo_2040_robot pololu_zumo_2040_robot)

pico_set_program_name(ZumoGrayLevel "ZumoGrayLevel")
pico_set_program_version(ZumoGrayLevel "0.1")

pico_enable_stdio_uart(ZumoGrayLevel 0)
pico_enable_stdio_usb(ZumoGrayLevel 1)

target_link_libraries(ZumoGrayLevel
        pico_stdlib
        hardware_spi
        pololu_zumo_2040_robot)

target_include_directories(ZumoGrayLevel PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/../alpha
        ${CMAKE_CURRENT_LIST_DIR}/../claro
        ${CMAKE_CURRENT_LIST_DIR}/../common
        ${CMAKE_CURRENT_LIST_DIR}/../ZumoWaypointFollower
)
target_compile_options(ZumoGrayLevel PRIVATE -Wall -Wextra)
pico_add_extra_outputs(ZumoGrayLevel)
