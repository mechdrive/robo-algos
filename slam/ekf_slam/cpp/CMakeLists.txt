cmake_minimum_required(VERSION 3.16)
project(ekf_slam LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT TARGET Eigen3::Eigen)
    find_package(Eigen3 3.3 QUIET)
    if(NOT TARGET Eigen3::Eigen)
        include(FetchContent)
        FetchContent_Declare(
            eigen
            GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
            GIT_TAG        3.4.0
            GIT_SHALLOW    TRUE
        )
        FetchContent_MakeAvailable(eigen)
    endif()
endif()

add_library(ekf_slam_lib STATIC ekf_slam.cpp)
target_include_directories(ekf_slam_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../common/cpp
)
target_link_libraries(ekf_slam_lib PUBLIC Eigen3::Eigen)

add_executable(ekf_slam_demo main.cpp)
target_link_libraries(ekf_slam_demo PRIVATE ekf_slam_lib)

option(BUILD_TESTS "Build GoogleTest suite" ON)
if(BUILD_TESTS)
    if(NOT TARGET GTest::gtest_main)
        find_package(GTest QUIET)
        if(NOT TARGET GTest::gtest_main)
            include(FetchContent)
            FetchContent_Declare(
                googletest
                GIT_REPOSITORY https://github.com/google/googletest.git
                GIT_TAG        v1.14.0
                GIT_SHALLOW    TRUE
            )
            set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
            FetchContent_MakeAvailable(googletest)
        endif()
    endif()
    enable_testing()
    add_executable(ekf_slam_test test_ekf_slam.cpp)
    target_link_libraries(ekf_slam_test PRIVATE ekf_slam_lib GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(ekf_slam_test)
endif()
