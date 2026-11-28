cmake_minimum_required(VERSION 3.14)
project(forward_kinematics_2dof LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Library ──────────────────────────────────────────────────────────────
add_library(fk_lib STATIC
    forward_kinematics.cpp
)
target_include_directories(fk_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# ── Demo executable ─────────────────────────────────────────────────────
add_executable(fk_demo main.cpp)
target_link_libraries(fk_demo PRIVATE fk_lib)

# ── Tests (Google Test, fetched automatically) ───────────────────────────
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
        # Prevent GTest from overriding the parent project's compiler/linker settings
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(googletest)
    endif()
endif()

enable_testing()

add_executable(fk_tests test_forward_kinematics.cpp)
target_link_libraries(fk_tests PRIVATE fk_lib GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(fk_tests)
