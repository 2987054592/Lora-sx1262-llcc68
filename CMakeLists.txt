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
set(CMAKE_PROJECT_NAME LoraCopy)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        common/LoraStruct.c
        common/LoraStruct.h
        App/FreertosTask/FreeRtosHandler.c
        App/FreertosTask/FreeRtosHandler.h
        App/UsartHandler/usartHandler.c
        App/UsartHandler/usartHandler.h
        App/Flash/bspFlash.c
        App/Flash/bspFlash.h
        App/Tcp/TcpDataProcess.c
        App/Tcp/TcpDataProcess.h
        common/LoraDevice.c
        common/LoraDevice.h
        common/LoraManager.c
        common/LoraManager.h)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Semtech 官方 LR11XX 驱动(SWDR001):默认不含 WiFi/GNSS,本项目需要这些
# 定位能力,故在 add_subdirectory 之前打开 geolocation 开关。
set(LR11XX_DRIVER_GEOLOCATION ON)
add_subdirectory(SWDR001/src)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    sx1262/src/driver_sx1262.c
    sx1262/interface/driver_sx1262_interface_template.c
    # sx1262/example/driver_sx1262_lora.c 已剔除:厂商示例代码,未适配 ctx 签名,工程无引用
    llcc68/src/driver_llcc68.c
    llcc68/interface/driver_llcc68_interface_template.c
    # llcc68/example/driver_llcc68_lora.c 已剔除:同上
    lr1121/interface/driver_lr1121_interface_template.c
    lr1121/lora_lr1121_map.c)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}/common
    ${CMAKE_CURRENT_SOURCE_DIR}/sx1262/src
    ${CMAKE_CURRENT_SOURCE_DIR}/sx1262/interface
    ${CMAKE_CURRENT_SOURCE_DIR}/sx1262/example
    ${CMAKE_CURRENT_SOURCE_DIR}/llcc68/src
    ${CMAKE_CURRENT_SOURCE_DIR}/llcc68/interface
    ${CMAKE_CURRENT_SOURCE_DIR}/llcc68/example
    ${CMAKE_CURRENT_SOURCE_DIR}/SWDR001/src
    ${CMAKE_CURRENT_SOURCE_DIR}/lr1121
    ${CMAKE_CURRENT_SOURCE_DIR}/lr1121/interface)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    # 关闭 lr11xx 驱动内部的 #warning(与 MCU0 工程定义一致)
    LR11XX_DISABLE_WARNINGS
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    lr11xx_driver

    # Add user defined libraries
)