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
    src/link/messages.cpp
    src/link/fault_injector.cpp
    src/link/udp_transport.cpp
    src/link/pty_transport.cpp
    src/sim/uav_model.cpp
    src/sim/sensors.cpp
    src/sim/waypoint_follower.cpp
    src/sim/flight_simulator.cpp
    src/nav/ekf.cpp
    src/fcs/failsafe_fsm.cpp
    src/recorder/blackbox.cpp
    src/hil/scenario.cpp
    src/hil/runner.cpp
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
    find_package(OpenGL REQUIRED)
    find_package(glfw3 3.3 QUIET)
    if(TARGET glfw)
        set(FLIGHTLINK_GLFW_TARGET glfw)
    elseif(TARGET glfw3::glfw)
        set(FLIGHTLINK_GLFW_TARGET glfw3::glfw)
    else()
        find_package(PkgConfig REQUIRED)
        pkg_check_modules(GLFW REQUIRED IMPORTED_TARGET glfw3)
        set(FLIGHTLINK_GLFW_TARGET PkgConfig::GLFW)
    endif()

    include(FetchContent)
    set(FLIGHTLINK_IMGUI_TAG "v1.91.8" CACHE STRING "Dear ImGui git tag for FetchContent")
    set(FLIGHTLINK_IMPLOT_TAG "v0.16" CACHE STRING "ImPlot git tag for FetchContent")

    if(FLIGHTLINK_IMGUI_DIR)
        set(FLIGHTLINK_IMGUI_SOURCE_DIR "${FLIGHTLINK_IMGUI_DIR}")
    else()
        FetchContent_Declare(imgui
            GIT_REPOSITORY https://github.com/ocornut/imgui.git
            GIT_TAG ${FLIGHTLINK_IMGUI_TAG}
            GIT_SHALLOW TRUE)
        FetchContent_MakeAvailable(imgui)
        set(FLIGHTLINK_IMGUI_SOURCE_DIR "${imgui_SOURCE_DIR}")
    endif()

    if(FLIGHTLINK_IMPLOT_DIR)
        set(FLIGHTLINK_IMPLOT_SOURCE_DIR "${FLIGHTLINK_IMPLOT_DIR}")
    else()
        FetchContent_Declare(implot
            GIT_REPOSITORY https://github.com/epezent/implot.git
            GIT_TAG ${FLIGHTLINK_IMPLOT_TAG}
            GIT_SHALLOW TRUE)
        FetchContent_MakeAvailable(implot)
        set(FLIGHTLINK_IMPLOT_SOURCE_DIR "${implot_SOURCE_DIR}")
    endif()

    add_library(flightlink_imgui STATIC
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}/imgui.cpp
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}/imgui_demo.cpp
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}/imgui_draw.cpp
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}/imgui_tables.cpp
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}/imgui_widgets.cpp
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
        ${FLIGHTLINK_IMPLOT_SOURCE_DIR}/implot.cpp
        ${FLIGHTLINK_IMPLOT_SOURCE_DIR}/implot_items.cpp
    )
    target_include_directories(flightlink_imgui PUBLIC
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}
        ${FLIGHTLINK_IMGUI_SOURCE_DIR}/backends
        ${FLIGHTLINK_IMPLOT_SOURCE_DIR}
    )
    target_link_libraries(flightlink_imgui PUBLIC
        ${FLIGHTLINK_GLFW_TARGET}
        OpenGL::GL
    )

    add_executable(flightlink-gcs src/apps/gcs_main.cpp)
    target_link_libraries(flightlink-gcs PRIVATE flightlink_core flightlink_imgui)
endif()

# Optional Phase 5 UDP -> WebSocket bridge for vanilla HTML/Canvas GCS
if(FLIGHTLINK_BUILD_WEB)
    add_library(flightlink_web STATIC
        src/web/websocket.cpp
        src/web/websocket_server.cpp
    )
    target_include_directories(flightlink_web PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(flightlink_web PUBLIC flightlink_core)

    add_executable(flightlink-web src/apps/web_bridge_main.cpp)
    target_link_libraries(flightlink-web PRIVATE flightlink_web)
    target_compile_definitions(flightlink-web PRIVATE
        FLIGHTLINK_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/web"
    )
endif()

if(FLIGHTLINK_BUILD_TESTS)
    enable_testing()

    add_executable(test_core tests/test_core.cpp)
    target_link_libraries(test_core PRIVATE flightlink_core)
    add_test(NAME core.jitter COMMAND test_core)

    add_executable(test_headers tests/test_headers.cpp)
    target_link_libraries(test_headers PRIVATE flightlink_core)
    add_test(NAME core.headers COMMAND test_headers)

    add_executable(test_ring_buffer tests/test_ring_buffer.cpp)
    target_link_libraries(test_ring_buffer PRIVATE flightlink_core)
    add_test(NAME core.ring_buffer COMMAND test_ring_buffer)

    add_executable(test_protocol tests/test_protocol.cpp)
    target_link_libraries(test_protocol PRIVATE flightlink_core)
    add_test(NAME link.protocol COMMAND test_protocol)

    add_executable(test_transport tests/test_transport.cpp)
    target_link_libraries(test_transport PRIVATE flightlink_core)
    add_test(NAME link.transport COMMAND test_transport)

    add_executable(test_failsafe tests/test_failsafe.cpp)
    target_link_libraries(test_failsafe PRIVATE flightlink_core)
    add_test(NAME fcs.failsafe COMMAND test_failsafe)

    add_executable(test_sim tests/test_sim.cpp)
    target_link_libraries(test_sim PRIVATE flightlink_core)
    add_test(NAME sim.model COMMAND test_sim)

    add_executable(test_ekf tests/test_ekf.cpp)
    target_link_libraries(test_ekf PRIVATE flightlink_core)
    add_test(NAME nav.ekf COMMAND test_ekf)

    add_executable(test_blackbox tests/test_blackbox.cpp)
    target_link_libraries(test_blackbox PRIVATE flightlink_core)
    add_test(NAME recorder.blackbox COMMAND test_blackbox)
    # test_blackbox also verifies one-byte CRC tail truncation via truncated_tail_bytes.

    add_executable(test_hil tests/test_hil.cpp)
    target_link_libraries(test_hil PRIVATE flightlink_core)
    target_compile_definitions(test_hil PRIVATE FLIGHTLINK_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME hil.scenario COMMAND test_hil)

    add_test(NAME hil.gps_denied_rtl
             COMMAND flightlink-hil ${CMAKE_CURRENT_SOURCE_DIR}/scenarios/gps_denied_rtl.cfg)
    add_test(NAME hil.link_loss_wind
             COMMAND flightlink-hil ${CMAKE_CURRENT_SOURCE_DIR}/scenarios/link_loss_wind.cfg)

    add_test(NAME app.uav_smoke
             COMMAND flightlink-uav --no-net --auto-mission --duration-s 1.0)

    if(FLIGHTLINK_BUILD_WEB)
        add_executable(test_web tests/test_web.cpp)
        target_link_libraries(test_web PRIVATE flightlink_web)
        target_compile_definitions(test_web PRIVATE
            FLIGHTLINK_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
        )
        add_test(NAME web.protocol COMMAND test_web)
    endif()

    if(FLIGHTLINK_BUILD_GCS)
        add_test(NAME app.gcs_help COMMAND flightlink-gcs --help)
    endif()
endif()
