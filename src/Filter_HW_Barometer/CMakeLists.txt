# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu

set(FILTER_NAME Filter_HW_Barometer)

add_library(${FILTER_NAME} SHARED
    src/CBarometerFilter.h
    src/CBarometerFilter.cpp
    src/api/betaflight/CBarometerBetaFlight.h
    src/api/betaflight/CBarometerBetaFlight.cpp)
        
target_link_directories(${FILTER_NAME}
    PUBLIC
        ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})

target_link_libraries(${FILTER_NAME}
    PUBLIC
        CycToolkit
        CycCore)

if (WIN32)
    target_link_libraries(${FILTER_NAME} PUBLIC libconfig++)
else ()
    target_link_libraries(${FILTER_NAME} PUBLIC config++)
endif()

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
    add_executable(tu_Barometer
        src/tu_Barometer.cpp
        src/api/betaflight/CBarometerBetaFlight.h
        src/api/betaflight/CBarometerBetaFlight.cpp)
            
    target_link_directories(tu_Barometer
        PUBLIC 
            ${CyC_THIRD_PARTY_LIBRARY_DIRECTORIES})

    target_link_libraries(tu_Barometer
        PUBLIC
            CycToolkit
            ${FILTER_NAME})

    if (WIN32)
        target_link_libraries(tu_Barometer PUBLIC libconfig++)
    else ()
        target_link_libraries(tu_Barometer PUBLIC config++ fmt)
    endif()

    if (Build_Robot_BetaFlight)
        add_definitions(-DBuild_Robot_BetaFlight)
        target_link_libraries(${FILTER_NAME} PRIVATE Robot_BetaFlight)
    endif (Build_Robot_BetaFlight)
endif()
