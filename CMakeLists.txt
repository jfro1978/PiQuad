# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

cmake_minimum_required(VERSION 3.13)

# This layout is intentionally compatible with the official Raspberry Pi Pico
# VS Code extension and with normal command-line Pico SDK builds.
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(pico_sdk_import.cmake)

project(PiQuadPico C CXX ASM)

pico_sdk_init()

add_executable(PiQuadPico
    src/main.cpp
    src/pid.cpp
    src/mpu6050.cpp
    src/receiver.cpp
    src/esc.cpp
)

target_include_directories(PiQuadPico PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/src
)

target_link_libraries(PiQuadPico
    pico_stdlib
    hardware_i2c
    hardware_pwm
    hardware_gpio
    hardware_irq
)

pico_enable_stdio_usb(PiQuadPico 1)
pico_enable_stdio_uart(PiQuadPico 0)

pico_add_extra_outputs(PiQuadPico)
