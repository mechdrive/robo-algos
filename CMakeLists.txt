cmake_minimum_required(VERSION 3.16)
project(robo-algos LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

find_package(Eigen3 3.3 QUIET)
if(NOT TARGET Eigen3::Eigen)
    message(STATUS "Eigen3 not found on system; fetching via FetchContent...")
    FetchContent_Declare(
        eigen
        GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
        GIT_TAG        3.4.0
        GIT_SHALLOW    TRUE
    )
    FetchContent_MakeAvailable(eigen)
endif()

enable_testing()

find_package(GTest QUIET)
if(NOT TARGET GTest::gtest_main)
    message(STATUS "GTest not found on system; fetching via FetchContent...")
    FetchContent_Declare(
        googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG        v1.14.0
        GIT_SHALLOW    TRUE
    )
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
endif()

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/common/cpp
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# Phase 1: Foundations
add_subdirectory(kinematics/transforms_2d/cpp)
add_subdirectory(kinematics/forward_kinematics_2dof/cpp)
add_subdirectory(kinematics/inverse_kinematics_2dof/cpp)
add_subdirectory(control/pid/cpp)

# Phase 2: Path Planning
add_subdirectory(path_planning/dijkstra/cpp)
add_subdirectory(path_planning/astar/cpp)
add_subdirectory(path_planning/rrt/cpp)
add_subdirectory(path_planning/rrt_star/cpp)

# Phase 3: State Estimation
add_subdirectory(localization/kalman_filter_1d/cpp)
add_subdirectory(localization/kalman_filter_2d/cpp)
add_subdirectory(localization/extended_kalman_filter/cpp)
add_subdirectory(localization/particle_filter/cpp)

# Phase 4: Path Tracking & Advanced Kinematics
add_subdirectory(path_tracking/pure_pursuit/cpp)
add_subdirectory(path_tracking/stanley/cpp)
add_subdirectory(kinematics/dh_parameters/cpp)
add_subdirectory(kinematics/jacobian_ik_6dof/cpp)

# Phase 5: Advanced Planning, SLAM, Benchmarks & Optional pybind11
add_subdirectory(path_planning/dynamic_window_approach/cpp)
add_subdirectory(slam/ekf_slam/cpp)
add_subdirectory(benchmarks/cpp)

option(BUILD_PYTHON_BINDINGS "Build pybind11 Python bindings" OFF)
if(BUILD_PYTHON_BINDINGS)
    add_subdirectory(bindings)
endif()

# Phase 6: Embedded Hardware Host Verification Suites
add_subdirectory(hardware_demos/imu_kalman_stm32_esp32)
add_subdirectory(hardware_demos/pid_motor_encoder)
add_subdirectory(hardware_demos/odometry_pure_pursuit_2wd)
