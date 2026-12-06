# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu

set(ROBOT_NAME Robot_Livox)
set(Robot_Livox_PATH "${CyC_THIRD_PARTY}/Livox-SDK2/${CyC_LIBS_BINARY_KEY}/lib" CACHE STRING "Robot_Livox_PATH")

add_library(${ROBOT_NAME} STATIC
	src/CLivoxApi.cpp
	src/CLivoxApi.h)

target_include_directories(${ROBOT_NAME}
	PUBLIC
        ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES}
		${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CyC_THIRD_PARTY}/Livox-SDK2/include)

target_link_directories(${ROBOT_NAME}
    PUBLIC
        ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES}
        ${CyC_THIRD_PARTY}/Livox-SDK2/${CyC_LIBS_BINARY_KEY}/lib)

target_link_libraries(${ROBOT_NAME}
	PUBLIC
		CycToolkit
        livox_lidar_sdk_shared)

if (WIN32)
    target_compile_definitions(${ROBOT_NAME} PRIVATE _SILENCE_STDEXT_ARR_ITERS_DEPRECATION_WARNING)
endif()

# Test units
if (Build_UnitTests)
    add_executable(tu_Livox src/tu_Livox.cpp)
    target_link_directories(tu_Livox PUBLIC ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})
    target_link_libraries(tu_Livox PUBLIC CycToolkit ${CyC_OPENCV_WORLD} ${ROBOT_NAME})
    if (WIN32)
        target_compile_definitions(tu_Livox PRIVATE _SILENCE_STDEXT_ARR_ITERS_DEPRECATION_WARNING)
    endif()
    if (WIN32)
        target_link_libraries(tu_Livox PUBLIC libconfig++)
    else ()
        target_link_libraries(tu_Livox PUBLIC config++ pthread fmt)
    endif()
endif()
