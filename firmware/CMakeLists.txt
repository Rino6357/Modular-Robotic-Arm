cmake_minimum_required(VERSION 3.13)

# Use the custom Rev 1 Robot Arm Joint PCB board definition (16 MB W25Q128 flash,
# no LED on GP25 since GP25 drives A4988 MS1).
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards)
set(PICO_BOARD robot_arm_node CACHE STRING "Target RP2040 board definition")

# Pull in Raspberry Pi Pico SDK (requires PICO_SDK_PATH environment variable)
include(pico_sdk_import.cmake)

project(modular_robotic_arm_firmware C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

# Build-time axis address (1..6) and CAN bus settings
set(NODE_ID 1 CACHE STRING "Joint CAN node ID (1..6)")
set(CAN_BITRATE 500000 CACHE STRING "CAN bus bitrate in bits/sec")

# ---- Shared CAN bus static library (can2040 on PIO0 + can_bus wrapper) ------
add_library(can_bus STATIC
    can_bus.c
    third_party/can2040/src/can2040.c
)
target_include_directories(can_bus PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/third_party/can2040/src
)
target_compile_definitions(can_bus PUBLIC
    CAN_BITRATE=${CAN_BITRATE}u
)
target_link_libraries(can_bus PUBLIC
    pico_stdlib
    hardware_pio
    hardware_dma
    hardware_irq
    hardware_sync
    hardware_clocks
)

# ---- Axis joint node firmware (node.uf2) ------------------------------------
add_executable(node
    node.c
    as5600.c
)
pico_generate_pio_header(node ${CMAKE_CURRENT_LIST_DIR}/stepper.pio)

target_compile_definitions(node PRIVATE
    NODE_ID=${NODE_ID}
)
target_link_libraries(node PRIVATE
    pico_stdlib
    hardware_pio
    hardware_clocks
    hardware_i2c
    can_bus
)
pico_enable_stdio_usb(node 1)
pico_enable_stdio_uart(node 0)
pico_add_extra_outputs(node)

# ---- USB-serial to CAN host controller firmware (host.uf2) ------------------
add_executable(host
    host.c
)
target_link_libraries(host PRIVATE
    pico_stdlib
    can_bus
)
pico_enable_stdio_usb(host 1)
pico_enable_stdio_uart(host 0)
pico_add_extra_outputs(host)
