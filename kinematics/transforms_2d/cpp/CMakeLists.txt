cmake_minimum_required(VERSION 3.14)
project(transforms_2d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --------------------------------------------------------------------------
# Find Eigen3 — try system install first, fall back to a header-only fetch
# --------------------------------------------------------------------------
if(NOT TARGET Eigen3::Eigen)
    find_package(Eigen3 3.3 QUIET)
    if(NOT TARGET Eigen3::Eigen)
        message(STATUS "Eigen3 not found on system; fetching via FetchContent...")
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

# --------------------------------------------------------------------------
# Library
# --------------------------------------------------------------------------
add_library(transforms_2d_lib STATIC
    transforms_2d.cpp
)
target_include_directories(transforms_2d_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(transforms_2d_lib PUBLIC Eigen3::Eigen)

# --------------------------------------------------------------------------
# Demo executable
# --------------------------------------------------------------------------
add_executable(transforms_2d_demo main.cpp)
target_link_libraries(transforms_2d_demo PRIVATE transforms_2d_lib)

# --------------------------------------------------------------------------
# GoogleTest
# --------------------------------------------------------------------------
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

add_executable(transforms_2d_test test_transforms_2d.cpp)
target_link_libraries(transforms_2d_test
    PRIVATE transforms_2d_lib GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(transforms_2d_test)
