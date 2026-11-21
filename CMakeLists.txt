cmake_minimum_required(VERSION 3.13)

# Raspberry Pi Pico W on a Cytron ROBO PICO, C SDK 2.x + FreeRTOS (single core).
set(PICO_BOARD pico_w CACHE STRING "Board type")
include(pico_sdk_import.cmake)

# FreeRTOS kernel: git submodule in lib/FreeRTOS-Kernel by default
# (git submodule update --init). Override with -DFREERTOS_KERNEL_PATH=... or env var.
if (NOT DEFINED FREERTOS_KERNEL_PATH)
    if (DEFINED ENV{FREERTOS_KERNEL_PATH})
        set(FREERTOS_KERNEL_PATH $ENV{FREERTOS_KERNEL_PATH})
    else ()
        set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/lib/FreeRTOS-Kernel)
    endif ()
endif ()
if (NOT EXISTS ${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)
    message(FATAL_ERROR "FreeRTOS kernel not found at ${FREERTOS_KERNEL_PATH}. "
                        "Run: git submodule update --init")
endif ()
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)

project(robocar C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

set(SRC_DIRS
    ${CMAKE_CURRENT_LIST_DIR}/config
    ${CMAKE_CURRENT_LIST_DIR}/rtos
    ${CMAKE_CURRENT_LIST_DIR}/drivers/board
    ${CMAKE_CURRENT_LIST_DIR}/drivers/imu
    ${CMAKE_CURRENT_LIST_DIR}/subsystems/buddy1_wifi_telemetry
    ${CMAKE_CURRENT_LIST_DIR}/subsystems/buddy2_motion_control
    ${CMAKE_CURRENT_LIST_DIR}/subsystems/buddy3_line_barcode
    ${CMAKE_CURRENT_LIST_DIR}/subsystems/buddy4_imu_terrain
    ${CMAKE_CURRENT_LIST_DIR}/subsystems/buddy5_obstacle_avoidance
    ${CMAKE_CURRENT_LIST_DIR}/vehicle_controller
)

add_executable(robocar
    rtos/main.c
    rtos/faults.c
    rtos/console.c
    vehicle_controller/controller.c
    vehicle_controller/pickup.c
    drivers/board/gpio_irq.c
    drivers/board/storage.c
    drivers/board/ui.c
    drivers/imu/soft_i2c.c
    subsystems/buddy1_wifi_telemetry/telemetry.c
    subsystems/buddy1_wifi_telemetry/frame.c
    subsystems/buddy2_motion_control/motion.c
    subsystems/buddy2_motion_control/motion_calc.c
    subsystems/buddy3_line_barcode/line.c
    subsystems/buddy3_line_barcode/line_logic.c
    subsystems/buddy3_line_barcode/barcode.c
    subsystems/buddy3_line_barcode/barcode_scan.c
    subsystems/buddy3_line_barcode/code39.c
    subsystems/buddy4_imu_terrain/imu.c
    subsystems/buddy4_imu_terrain/hump.c
    subsystems/buddy5_obstacle_avoidance/scanner.c
    subsystems/buddy5_obstacle_avoidance/obstacle_profile.c
)

pico_generate_pio_header(robocar ${CMAKE_CURRENT_LIST_DIR}/drivers/board/ws2812.pio)

# FreeRTOSConfig.h and lwipopts.h live in rtos/. wifi_secrets.h (private, not in git)
# goes in subsystems/buddy1_wifi_telemetry/; without it telemetry is compiled out.
target_include_directories(robocar PRIVATE ${SRC_DIRS})

target_link_libraries(robocar
    pico_stdlib
    hardware_adc
    hardware_pwm
    hardware_pio
    hardware_flash
    pico_flash
    pico_cyw43_arch_lwip_sys_freertos
    pico_lwip_mqtt
    FreeRTOS-Kernel
    FreeRTOS-Kernel-Heap4
)

pico_enable_stdio_usb(robocar 1)
pico_enable_stdio_uart(robocar 0)
pico_add_extra_outputs(robocar)

# FreeRTOS runs single-core (SMP off), so core 1 never executes from flash.
# Without this, flash_safe_execute() refuses to write on RP2040 + FreeRTOS
# (PICO_ERROR_NOT_PERMITTED) and calibrations are never saved.
target_compile_definitions(robocar PRIVATE PICO_FLASH_ASSUME_CORE1_SAFE=1)

target_compile_options(robocar PRIVATE -Wall -Wextra -Wno-unused-parameter)
