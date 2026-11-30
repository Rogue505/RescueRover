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
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PICO_BOARD pico2 CACHE STRING "Board type")
set(PICO_PLATFORM rp2350-arm-s CACHE STRING "Platform")

include(pico_sdk_import.cmake)

project(rescuerover_sensors C CXX ASM)
pico_sdk_init()

add_executable(rescuerover_sensors
    src/rescuerover.c            # all RescueRover firmware
    lib/mlx90640/MLX90640_API.c  # Melexis thermal-camera library (Apache-2.0)
)

target_include_directories(rescuerover_sensors PRIVATE ${CMAKE_CURRENT_LIST_DIR}/lib/mlx90640)

target_link_libraries(rescuerover_sensors
    pico_stdlib
    pico_multicore
    hardware_i2c
    hardware_uart
    hardware_adc
    hardware_pio
    hardware_watchdog
    hardware_sync
)

# USB = test display / debug console; UART0 is the Raspberry Pi 4 link.
pico_enable_stdio_usb(rescuerover_sensors 1)
pico_enable_stdio_uart(rescuerover_sensors 0)

pico_add_extra_outputs(rescuerover_sensors)
