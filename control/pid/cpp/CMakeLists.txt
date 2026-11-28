cmake_minimum_required(VERSION 3.14)
project(pid_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---------------------------------------------------------------------------
# PID library (static)
# ---------------------------------------------------------------------------
add_library(pid_lib STATIC
    pid.cpp
    pid.hpp
)
target_include_directories(pid_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# ---------------------------------------------------------------------------
# Demo executable
# ---------------------------------------------------------------------------
add_executable(pid_demo main.cpp)
target_link_libraries(pid_demo PRIVATE pid_lib)

# ---------------------------------------------------------------------------
# Tests (GoogleTest)
# ---------------------------------------------------------------------------
option(BUILD_TESTS "Build the GoogleTest test suite" ON)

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
            # Prevent GoogleTest from overriding compiler/linker settings on Windows
            set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
            FetchContent_MakeAvailable(googletest)
        endif()
    endif()

    enable_testing()

    add_executable(pid_test test_pid.cpp)
    target_link_libraries(pid_test PRIVATE pid_lib GTest::gtest_main)

    include(GoogleTest)
    gtest_discover_tests(pid_test)
endif()
