cmake_minimum_required(VERSION 3.16)
project(rrt_planner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(rrt_lib STATIC rrt.cpp)
target_include_directories(rrt_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(rrt_demo main.cpp)
target_link_libraries(rrt_demo PRIVATE rrt_lib)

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
    add_executable(rrt_test test_rrt.cpp)
    target_link_libraries(rrt_test PRIVATE rrt_lib GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(rrt_test)
endif()
