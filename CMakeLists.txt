cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME 04_MotionControl_Board_New)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

file(GLOB_RECURSE LVGL_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/lvgl/src/*.c
)
# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # ---- comm: 通信与命令 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/comm/can_comm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/comm/cmd_parser.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/comm/cmd_executor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/comm/cmd_table.c
    # ---- fsm: 状态机 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fsm/fsm_core.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fsm/fsm_states.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fsm/drone_door_fsm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fsm/center_fsm.c
    # ---- motor: 电机与运动算法 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/motor/motor_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/motor/motion_alg.c
    # ---- sensor: 传感器 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/sensor/sensor_detect.c
    # ---- storage: 存储 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/storage/param_storage.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/storage/spi_flash.c
    # ---- system: 系统工具 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/system/system_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/system/led_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/system/log_system.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/system/task_sched.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/system/key.c
    # ---- display: 显示驱动 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/display/tftlcd.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/display/lv_port_disp.c
    # ---- ui: LVGL 页面 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ui/app.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ui/input.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ui/ui_common.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ui/page_main.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ui/page_param.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ui/page_gpio.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ui/page_flow.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ui/ui_popup.c
    ${LVGL_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/comm
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/fsm
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/sensor
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/storage
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/system
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/display
    ${CMAKE_CURRENT_SOURCE_DIR}/lvgl
    ${CMAKE_CURRENT_SOURCE_DIR}/lvgl/src
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    LV_LVGL_H_INCLUDE_SIMPLE=1
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
