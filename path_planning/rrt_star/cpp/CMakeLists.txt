cmake_minimum_required(VERSION 3.16)
project(rrt_star_planner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(rrt_star_lib STATIC rrt_star.cpp)
target_include_directories(rrt_star_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(rrt_star_demo main.cpp)
target_link_libraries(rrt_star_demo PRIVATE rrt_star_lib)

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
    add_executable(rrt_star_test test_rrt_star.cpp)
    target_link_libraries(rrt_star_test PRIVATE rrt_star_lib GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(rrt_star_test)
endif()
