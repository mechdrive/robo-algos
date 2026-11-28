cmake_minimum_required(VERSION 3.16)
project(astar_planner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(astar_lib STATIC astar.cpp)
target_include_directories(astar_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../common/cpp
)

add_executable(astar_demo main.cpp)
target_link_libraries(astar_demo PRIVATE astar_lib)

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
    add_executable(astar_test test_astar.cpp)
    target_link_libraries(astar_test PRIVATE
        astar_lib
        GTest::gtest_main
    )
    target_include_directories(astar_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../../dijkstra/cpp
    )
    include(GoogleTest)
    gtest_discover_tests(astar_test)
endif()
