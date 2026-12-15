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
set(CMAKE_PROJECT_NAME yq-task3-f1)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
    Drivers/DeviceDriver/Display_I2C/display_i2c.c)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Recursively collect sources and include directories from Drivers/DeviceDriver
file(GLOB_RECURSE DEVICE_DRIVER_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/DeviceDriver/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/DeviceDriver/*.s"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/DeviceDriver/*.S"
)
file(GLOB_RECURSE DEVICE_DRIVER_HEADERS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/DeviceDriver/*.h"
)
set(DEVICE_DRIVER_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/DeviceDriver"
)
foreach(header_file ${DEVICE_DRIVER_HEADERS})
    get_filename_component(header_dir "${header_file}" DIRECTORY)
    list(APPEND DEVICE_DRIVER_INCLUDE_DIRS "${header_dir}")
endforeach()
list(REMOVE_DUPLICATES DEVICE_DRIVER_INCLUDE_DIRS)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${DEVICE_DRIVER_SOURCES}
    Middlewares/SEGGER_RTT/SEGGER_RTT.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${DEVICE_DRIVER_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/SEGGER_RTT
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
