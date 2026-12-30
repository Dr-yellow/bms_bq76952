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
set(CMAKE_PROJECT_NAME bms_bq76952)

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

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        Core/App/Debug/Com_debug.c
        Core/App/Debug/Com_debug.h
        Core/App/Drivers/delay.c
        Core/App/Drivers/delay.h
        Core/App/Drivers/bq76952_i2c.c
        Core/App/Drivers/bq76952_i2c.h
        Core/App/BSP/bms_app.c
        Core/App/BSP/bms_app.h
        Core/App/Drivers/bq76952_Init.c
        Core/App/Drivers/bq76952_Init.h
        Core/App/Drivers/bq76952.c
        Core/App/Drivers/bq76952.h
        Core/App/BSP/Core/bms_monitor.h
        Core/App/BSP/Core/bms_monitor.c
        Core/App/BSP/Core/bms_protectInit.c
        Core/App/BSP/Core/bms_analysis.c
        Core/App/BSP/Core/bms_global.c
        Core/App/BSP/Core/bms_utils.c
        # Core/App/BSP/Core/bms_energy.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Core/App/Debug
    Core/App/Drivers
    Core/App/BSP
    Core/App/BSP/Core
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
