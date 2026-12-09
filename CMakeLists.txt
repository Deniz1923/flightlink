cmake_minimum_required(VERSION 3.25)

project(flightlink
    VERSION 0.1.0
    DESCRIPTION "Real-time C++20 UAV telemetry, 9-state EKF sensor fusion, and HIL fault-injection simulator"
    LANGUAGES CXX
)

option(FLIGHTLINK_BUILD_TESTS "Build unit and HIL tests" ON)
option(FLIGHTLINK_BUILD_GCS "Build native Dear ImGui + ImPlot desktop GCS (Phase 4)" OFF)
option(FLIGHTLINK_BUILD_WEB "Build UDP-to-WebSocket bridge for browser GCS (Phase 5)" OFF)
option(FLIGHTLINK_ENABLE_ASAN "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(FLIGHTLINK_ENABLE_TSAN "Enable ThreadSanitizer" OFF)
option(FLIGHTLINK_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(FLIGHTLINK_ENABLE_ASAN AND FLIGHTLINK_ENABLE_TSAN)
    message(FATAL_ERROR "Cannot enable ASan/UBSan and TSan at the same time.")
endif()

add_library(flightlink_options INTERFACE)
target_compile_features(flightlink_options INTERFACE cxx_std_20)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(flightlink_options INTERFACE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wsign-conversion
        -Wshadow
        -Wnon-virtual-dtor
    )
    if(FLIGHTLINK_WARNINGS_AS_ERRORS)
        target_compile_options(flightlink_options INTERFACE -Werror)
    endif()
    if(FLIGHTLINK_ENABLE_ASAN)
        target_compile_options(flightlink_options INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(flightlink_options INTERFACE -fsanitize=address,undefined)
    endif()
    if(FLIGHTLINK_ENABLE_TSAN)
        target_compile_options(flightlink_options INTERFACE -fsanitize=thread -fno-omit-frame-pointer)
        target_link_options(flightlink_options INTERFACE -fsanitize=thread)
    endif()
endif()

# Core zero-dependency C++20 library
add_library(flightlink_core STATIC
    src/core/jitter_stats.cpp
    src/link/crc16.cpp
    src/link/frame.cpp
    src/link/fault_injector.cpp
    src/sim/uav_model.cpp
    src/sim/sensors.cpp
    src/nav/ekf.cpp
    src/fcs/failsafe_fsm.cpp
    src/recorder/blackbox.cpp
)

target_include_directories(flightlink_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(flightlink_core PUBLIC flightlink_options)

# Core executables
add_executable(flightlink-uav src/apps/uav_main.cpp)
target_link_libraries(flightlink-uav PRIVATE flightlink_core)

add_executable(flightlink-hil src/apps/hil_main.cpp)
target_link_libraries(flightlink-hil PRIVATE flightlink_core)

# Optional Phase 4 native ImGui + ImPlot GCS
if(FLIGHTLINK_BUILD_GCS)
    add_executable(flightlink-gcs src/apps/gcs_main.cpp)
    target_link_libraries(flightlink-gcs PRIVATE flightlink_core)
endif()

# Optional Phase 5 UDP -> WebSocket bridge for vanilla HTML/Canvas GCS
if(FLIGHTLINK_BUILD_WEB)
    add_executable(flightlink-web src/apps/web_bridge_main.cpp)
    target_link_libraries(flightlink-web PRIVATE flightlink_core)
endif()

if(FLIGHTLINK_BUILD_TESTS)
    enable_testing()

    add_executable(test_ring_buffer tests/test_ring_buffer.cpp)
    target_link_libraries(test_ring_buffer PRIVATE flightlink_core)
    add_test(NAME core.ring_buffer COMMAND test_ring_buffer)

    add_executable(test_protocol tests/test_protocol.cpp)
    target_link_libraries(test_protocol PRIVATE flightlink_core)
    add_test(NAME link.protocol COMMAND test_protocol)

    add_executable(test_failsafe tests/test_failsafe.cpp)
    target_link_libraries(test_failsafe PRIVATE flightlink_core)
    add_test(NAME fcs.failsafe COMMAND test_failsafe)
endif()
