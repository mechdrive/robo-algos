cmake_minimum_required(VERSION 3.16)
project(dynamic_window_approach LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(dwa_lib STATIC dynamic_window_approach.cpp)
target_include_directories(dwa_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../common/cpp
)

add_executable(dwa_demo main.cpp)
target_link_libraries(dwa_demo PRIVATE dwa_lib)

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
    add_executable(dwa_test test_dynamic_window_approach.cpp)
    target_link_libraries(dwa_test PRIVATE dwa_lib GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(dwa_test)
endif()
