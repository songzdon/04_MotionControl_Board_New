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
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/key.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/motor_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/sensor_detect.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/can_comm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/drone_door_fsm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fsm_core.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fsm_states.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/motion_alg.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/center_fsm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/param_storage.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/spi.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/spi_flash.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/system_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/led_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/log_system.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/task_sched.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/cmd_parser.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/cmd_executor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/cmd_table.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/tftlcd.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/lv_port_disp.c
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
