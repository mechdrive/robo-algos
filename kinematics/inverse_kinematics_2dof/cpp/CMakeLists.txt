cmake_minimum_required(VERSION 3.14)
project(inverse_kinematics_2dof
    VERSION 1.0.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ── Library ──────────────────────────────────────────────────────────────
add_library(ik2dof STATIC
    inverse_kinematics.cpp
)
target_include_directories(ik2dof PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# ── Demo executable ─────────────────────────────────────────────────────
add_executable(ik_demo main.cpp)
target_link_libraries(ik_demo PRIVATE ik2dof)

# ── Tests (Google Test) ─────────────────────────────────────────────────
option(BUILD_TESTS "Build the Google Test suite" ON)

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

    add_executable(ik_tests test_inverse_kinematics.cpp)
    target_link_libraries(ik_tests PRIVATE ik2dof GTest::gtest_main)

    include(GoogleTest)
    gtest_discover_tests(ik_tests)
endif()
