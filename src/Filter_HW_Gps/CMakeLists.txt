# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu

set(FILTER_NAME Filter_HW_Gps)

#if (NOT Build_Filter_HW_Imu AND NOT Build_Filter_HW_Compass)
#    SET(EXTRA_COMPILING_FILES src/api/gps_bricklet_api/ip_connection.c)
#endif (NOT Build_Filter_HW_Imu AND NOT Build_Filter_HW_Compass)

if (WIN32)
	SET(EXTRA_UBLOX_SRC_FILES src/api/ublox_gps/Stream_win32.cpp)
endif (WIN32)

add_library(${FILTER_NAME} SHARED
	src/CGpsFilter.h
	src/CGpsFilter.cpp
	src/api/rs232/rs232.h 
	src/api/rs232/rs232.c
#	src/api/gps_bricklet_api/bricklet_gps_v2.h
#	src/api/gps_bricklet_api/bricklet_gps_v2.c
#	src/api/gps_bricklet_api/gps.h
#	src/api/gps_bricklet_api/gps.cpp
#	src/api/gps_bricklet_api/ip_connection.h
#	${EXTRA_COMPILING_FILES}
	src/api/ublox_gps/UbloxGPS.cpp
	src/api/ublox_gps/Print.cpp
	src/api/ublox_gps/Utils.cpp
	src/api/ublox_gps/SparkFun_u-blox_GNSS_Arduino_Library.cpp
	${EXTRA_UBLOX_SRC_FILES})

target_include_directories(${FILTER_NAME}
	PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/src/api/ublox_gps)

target_link_directories(${FILTER_NAME}
    PUBLIC 
        ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})
        
target_link_libraries(${FILTER_NAME}
    PUBLIC
        CycCore
        CycToolkit
        ${CyC_OPENCV_WORLD})

if (WIN32)
    target_link_libraries(${FILTER_NAME} PUBLIC libconfig++ ws2_32 winmm)
    target_compile_definitions(${FILTER_NAME} PRIVATE _CRT_SECURE_NO_WARNINGS)
    set_source_files_properties(
        src/api/ublox_gps/Print.cpp
        src/api/ublox_gps/Utils.cpp
        src/api/ublox_gps/SparkFun_u-blox_GNSS_Arduino_Library.cpp
        src/api/ublox_gps/Stream_win32.cpp
        PROPERTIES COMPILE_FLAGS "/w")
else ()
    target_link_libraries(${FILTER_NAME} PUBLIC config++)
    # The u-blox driver defines generic global classes (Stream, Print, Serial). Without -Bsymbolic the
    # dynamic linker binds them to same-named symbols already loaded in the process (e.g. poppler's
    # 'vtable for Stream', pulled in via Qt/OpenCV), so every virtual call lands in __cxa_pure_virtual.
    target_link_options(${FILTER_NAME} PRIVATE -Wl,-Bsymbolic)
endif()

if (Build_Robot_BetaFlight)
    target_link_libraries(${FILTER_NAME} PUBLIC Robot_BetaFlight)
    target_compile_definitions(${FILTER_NAME} PUBLIC -DBuild_Robot_BetaFlight)
endif ()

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
