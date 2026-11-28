cmake_minimum_required(VERSION 3.16)
project(kalman_filter_1d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(kf1d_lib STATIC kalman_filter_1d.cpp)
target_include_directories(kf1d_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(kf1d_demo main.cpp)
target_link_libraries(kf1d_demo PRIVATE kf1d_lib)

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
    add_executable(kf1d_test test_kalman_filter_1d.cpp)
    target_link_libraries(kf1d_test PRIVATE kf1d_lib GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(kf1d_test)
endif()
