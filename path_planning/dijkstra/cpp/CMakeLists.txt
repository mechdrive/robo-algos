cmake_minimum_required(VERSION 3.16)
project(dijkstra_planner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(dijkstra_lib STATIC dijkstra.cpp)
target_include_directories(dijkstra_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../common/cpp
)

add_executable(dijkstra_demo main.cpp)
target_link_libraries(dijkstra_demo PRIVATE dijkstra_lib)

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
    add_executable(dijkstra_test test_dijkstra.cpp)
    target_link_libraries(dijkstra_test PRIVATE dijkstra_lib GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(dijkstra_test)
endif()
