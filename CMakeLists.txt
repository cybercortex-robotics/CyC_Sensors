# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu

cmake_minimum_required(VERSION 3.10)
project(CyC_Sensors)
set(CMAKE_CXX_STANDARD 17)

######## USER DEFINED VARIABLES ########
# Folder for building the filters DLLs
set(CyC_FILTERS_PATH "filters")

# Folder with 3rdParty libraries
get_filename_component(CyC_THIRD_PARTY "${CMAKE_SOURCE_DIR}/../core/3rdParty" ABSOLUTE)

# Define the OpenCV version
set(CyC_OPENCV_VERSION "4.9.0")

# Define the CUDA Toolkit SDK version
set(CyC_CUDA_VERSION "11.8")

# Define the libtorch and torchvision versions
set(CyC_TORCH_VERSION "2.1.2")
set(CyC_ONNXRUNTIME_VERSION "1.16.3")
######## !USER DEFINED VARIABLES ########

if (NOT ANDROID)
    #set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY $<1:${CMAKE_SOURCE_DIR}/bin>)
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)
    set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/lib)
endif (NOT ANDROID)

if (WIN32)
    add_compile_definitions(_SILENCE_STDEXT_ARR_ITERS_DEPRECATION_WARNING)
endif()

# Add CyberCortex inference engine
add_subdirectory(CyC_inference)

if (NOT ANDROID)
    #set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY $<1:${CMAKE_SOURCE_DIR}/bin>)
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)
    set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/lib)
endif (NOT ANDROID)

# Include 3rdParty directories
include_directories(${CyC_THIRD_PARTY_INCLUDE_DIRECTORIES})
include_directories(CyC_inference/src/cyc_toolkit/src)
include_directories(CyC_inference/src/cyc_core/src)

# Include 3rdParty library directories
link_directories(${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})

# ENet (optional, used only by the Unity APIs)
find_path(CyC_ENET_INCLUDE_PATH
    NAMES enet/enet.h
    PATHS ${CyC_THIRD_PARTY}/enet-1.3.14/include
    NO_DEFAULT_PATH)
find_library(CyC_ENET_LIBRARY
    NAMES enet
    PATHS ${CyC_THIRD_PARTY}/enet-1.3.14/${CyC_LIBS_BINARY_KEY}/lib
    NO_DEFAULT_PATH)
if (NOT CyC_ENET_INCLUDE_PATH OR NOT CyC_ENET_LIBRARY)
    message(STATUS "No valid ENet library version found in the 3rdParty folder. Searching for a system level installation.")
    # Search header and library together, so the 3rdParty header is not mixed with a system library
    unset(CyC_ENET_INCLUDE_PATH CACHE)
    unset(CyC_ENET_LIBRARY CACHE)
    find_path(CyC_ENET_INCLUDE_PATH NAMES enet/enet.h)
    find_library(CyC_ENET_LIBRARY NAMES enet)
endif()
if (CyC_ENET_INCLUDE_PATH AND CyC_ENET_LIBRARY)
    set(CyC_ENET_FOUND TRUE)
    message(STATUS "ENet found: ${CyC_ENET_LIBRARY}. Unity APIs enabled.")
else()
    set(CyC_ENET_FOUND FALSE)
    message(STATUS "ENet not found. Unity APIs will be excluded from the build.")
endif()

# Build Robots
add_subdirectory(src/Robot_RealSense)
add_subdirectory(src/Robot_Livox)

# Hardware sensory filters
add_cyc_filter(Filter_HW_MonoCamera src/Filter_HW_MonoCamera)
add_cyc_filter(Filter_HW_RgbdCamera src/Filter_HW_RgbdCamera)
add_cyc_filter(Filter_HW_Imu src/Filter_HW_Imu)
add_cyc_filter(Filter_HW_Lidar src/Filter_HW_Lidar)
add_cyc_filter(Filter_HW_Gps src/Filter_HW_Gps)
add_cyc_filter(Filter_HW_Barometer src/Filter_HW_Barometer)
