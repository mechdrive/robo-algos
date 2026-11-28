cmake_minimum_required(VERSION 3.16)
project(imu_kalman_hw LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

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
    add_executable(imu_kalman_test test_imu_kalman.cpp)
    target_include_directories(imu_kalman_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(imu_kalman_test PRIVATE GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(imu_kalman_test)
endif()
