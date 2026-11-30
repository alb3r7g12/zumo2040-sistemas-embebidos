# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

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
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)
project(PicoLPBridge C CXX ASM)
pico_sdk_init()

# FreeRTOS SMP (submódulo FreeRTOS-Kernel en la raíz del repo; elige el port RP2350)
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/../../FreeRTOS-Kernel)
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)

if (NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/wifi_config.h)
    message(FATAL_ERROR "Falta wifi_config.h: copia wifi_config.example.h como wifi_config.h y pon la red del laboratorio")
endif()

add_executable(PicoLPBridge main.c audio.c ../common/mcp2515.c ../common/rtos_stats.c
        ../dsp/tonos.c ../dsp/fft.c)

pico_set_program_name(PicoLPBridge "PicoLPBridge")
pico_set_program_version(PicoLPBridge "0.1")

pico_enable_stdio_uart(PicoLPBridge 0)
pico_enable_stdio_usb(PicoLPBridge 1)

target_link_libraries(PicoLPBridge
        pico_stdlib
        hardware_adc
        hardware_dma
        hardware_spi
        hardware_watchdog
        pico_cyw43_arch_lwip_sys_freertos
        FreeRTOS-Kernel-Heap4)

target_include_directories(PicoLPBridge PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/../common
        ${CMAKE_CURRENT_LIST_DIR}/../dsp)
target_compile_options(PicoLPBridge PRIVATE -Wall -Wextra)
# El DSP corre 16 000 veces por segundo: optimizado aunque el IDE compile en Debug, y
# sus funciones por muestra en RAM (TONOS_RAMFUNC, ver ../dsp/tonos.h).
set_source_files_properties(audio.c ../dsp/tonos.c PROPERTIES COMPILE_OPTIONS "-O2")
target_compile_definitions(PicoLPBridge PRIVATE
        "TONOS_RAMFUNC=__attribute__((section(\".time_critical.tonos\")))")
pico_add_extra_outputs(PicoLPBridge)
