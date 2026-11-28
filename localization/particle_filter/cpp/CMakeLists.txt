cmake_minimum_required(VERSION 3.16)
project(particle_filter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(pf_lib STATIC particle_filter.cpp)
target_include_directories(pf_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../common/cpp
)

add_executable(pf_demo main.cpp)
target_link_libraries(pf_demo PRIVATE pf_lib)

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
    add_executable(pf_test test_particle_filter.cpp)
    target_link_libraries(pf_test PRIVATE pf_lib GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(pf_test)
endif()
