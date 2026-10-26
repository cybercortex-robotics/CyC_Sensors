# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu

set(FILTER_NAME Filter_HW_Imu)

add_library(${FILTER_NAME} SHARED
    src/CImuUtils.h
    src/CImuUtils.cpp
    src/CImuFilter.h
    src/CImuFilter.cpp
    src/CImuSim.h
    src/CImuSim.cpp
    src/api/MPU9250/CImuMPU9250_API.h
    src/api/MPU9250/CImuMPU9250_API.cpp
    src/api/MPU9250/rs232.h 
    src/api/MPU9250/rs232.c
    src/api/brick/CImuBrick_API.h
    src/api/brick/CImuBrick_API.cpp
    src/api/brick/brick_imu_v2.h
    src/api/brick/brick_imu_v2.cpp
    src/api/brick/ip_connection.h
    src/api/brick/ip_connection.cpp
    src/api/android/CNativeSensor_API.cpp
    src/api/android/CNativeSensor_API.h)

target_link_directories(${FILTER_NAME}
    PUBLIC
        ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})

# Unity API (requires ENet)
if (CyC_ENET_FOUND)
    target_sources(${FILTER_NAME} PRIVATE
        src/api/unity/CImuUnity_API.cpp
        src/api/unity/CImuUnity_API.h)
    target_include_directories(${FILTER_NAME} PUBLIC ${CyC_ENET_INCLUDE_PATH})
    target_link_libraries(${FILTER_NAME} PUBLIC ${CyC_ENET_LIBRARY})
    target_compile_definitions(${FILTER_NAME} PUBLIC ENABLE_UNITY_API)
endif ()

target_link_libraries(${FILTER_NAME}
    PUBLIC
        CycCore
        CycToolkit
        qtplot
        ${CyC_OPENCV_WORLD}
        Robot_RealSense)

if (WIN32)
    target_link_libraries(${FILTER_NAME} PUBLIC libconfig++ ws2_32 winmm)
else ()
    target_link_libraries(${FILTER_NAME} PUBLIC config++)
endif()

if (Build_Robot_BetaFlight)
    target_link_libraries(${FILTER_NAME} PUBLIC Robot_BetaFlight)
    target_compile_definitions(${FILTER_NAME} PUBLIC -DBuild_Robot_BetaFlight)
endif ()

if (Build_Robot_UnitreeA1)
    add_definitions(-DENABLE_UNITREEA1)
    target_link_libraries(${FILTER_NAME}
        PRIVATE
            Robot_UnitreeA1)
endif (Build_Robot_UnitreeA1)

# Build the filter into the filters folder
set_target_properties(${FILTER_NAME} PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
)
# Override config-specific paths to keep everything in the same folder
set_target_properties(${FILTER_NAME} PROPERTIES
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    ARCHIVE_OUTPUT_DIRECTORY_DEBUG "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    ARCHIVE_OUTPUT_DIRECTORY_RELEASE "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    ARCHIVE_OUTPUT_DIRECTORY_RELWITHDEBINFO "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    ARCHIVE_OUTPUT_DIRECTORY_MINSIZEREL "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"

    LIBRARY_OUTPUT_DIRECTORY_DEBUG "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    LIBRARY_OUTPUT_DIRECTORY_RELEASE "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    LIBRARY_OUTPUT_DIRECTORY_RELWITHDEBINFO "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    LIBRARY_OUTPUT_DIRECTORY_MINSIZEREL "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"

    RUNTIME_OUTPUT_DIRECTORY_DEBUG "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
    RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/${CyC_FILTERS_PATH}"
)

# Test units
if (${Build_UnitTests})
    add_executable(tu_Imu
        src/tu_Imu.cpp
        src/api/MPU9250/CImuMPU9250_API.h
        src/api/MPU9250/CImuMPU9250_API.cpp
        src/api/MPU9250/rs232.h 
        src/api/MPU9250/rs232.c)

    # ENet include path and ENABLE_UNITY_API come from ${FILTER_NAME} (PUBLIC)
    target_link_directories(tu_Imu
        PUBLIC
            ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})

    target_link_libraries(tu_Imu
        PUBLIC
            ${FILTER_NAME}
            CycToolkit
            ${CyC_OPENCV_WORLD}
            Robot_RealSense)

    if (WIN32)
        target_link_libraries(tu_Imu PUBLIC libconfig++)
    else ()
        target_link_libraries(tu_Imu PUBLIC config++ fmt)
    endif()
endif()
