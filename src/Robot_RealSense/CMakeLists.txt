# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu

set(ROBOT_NAME Robot_RealSense)

add_library(${ROBOT_NAME} STATIC
	src/CRealSense2Api.cpp
	src/CRealSense2Api.h)

target_include_directories(${ROBOT_NAME}
	PUBLIC
        ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES}
        ${CMAKE_CURRENT_SOURCE_DIR}/src)

target_link_directories(${ROBOT_NAME}
    PUBLIC
        ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})

target_link_libraries(${ROBOT_NAME}
	PUBLIC
		CycToolkit)

if (CMAKE_CROSSCOMPILING)
    # Raspberry Pi 5: librealsense is built from source into the sysroot's /usr/local by
    # scripts/rpi5_build_realsense.sh. librealsense2-all.a bundles realsense2 with its static
    # dependencies (rsutils, realsense-file, lz4, sqlite, fastcdr); libusb stays shared.
    # The cross compiler doesn't search <sysroot>/usr/local/include by itself.
    target_include_directories(${ROBOT_NAME} SYSTEM PUBLIC ${CMAKE_SYSROOT}/usr/local/include)
    target_link_libraries(${ROBOT_NAME} PUBLIC realsense2-all usb-1.0 pthread ${CMAKE_DL_LIBS})
else ()
    target_include_directories(${ROBOT_NAME} PUBLIC ${CyC_THIRD_PARTY}/realsense-2.50.0/include)
    target_link_directories(${ROBOT_NAME} PUBLIC ${CyC_THIRD_PARTY}/realsense-2.50.0/${CyC_LIBS_BINARY_KEY}/lib)
    target_link_libraries(${ROBOT_NAME} PUBLIC realsense2)
endif ()

if (WIN32)
    target_compile_definitions(${ROBOT_NAME} PRIVATE _SILENCE_STDEXT_ARR_ITERS_DEPRECATION_WARNING)
endif()

# Test units
if (Build_UnitTests)
    add_executable(tu_RealSense src/tu_RealSense.cpp)
    target_link_directories(tu_RealSense PUBLIC ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})
    target_link_libraries(tu_RealSense PUBLIC CycToolkit ${CyC_OPENCV_WORLD} ${ROBOT_NAME})
    if (WIN32)
        target_link_libraries(tu_RealSense PUBLIC libconfig++)
    else ()
        target_link_libraries(tu_RealSense PUBLIC config++ pthread fmt)
    endif()
endif()
