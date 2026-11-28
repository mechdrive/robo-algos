cmake_minimum_required(VERSION 3.16)
project(jacobian_ik_6dof LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT TARGET Eigen3::Eigen)
    find_package(Eigen3 3.3 QUIET)
    if(NOT TARGET Eigen3::Eigen)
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

add_library(jacobian_ik_6dof_lib STATIC jacobian_ik_6dof.cpp)
target_include_directories(jacobian_ik_6dof_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../dh_parameters/cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../common/cpp
)
target_link_libraries(jacobian_ik_6dof_lib PUBLIC Eigen3::Eigen)

add_executable(jacobian_ik_6dof_demo main.cpp)
target_link_libraries(jacobian_ik_6dof_demo PRIVATE jacobian_ik_6dof_lib)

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
    add_executable(jacobian_ik_6dof_test test_jacobian_ik_6dof.cpp)
    target_link_libraries(jacobian_ik_6dof_test PRIVATE jacobian_ik_6dof_lib GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(jacobian_ik_6dof_test)
endif()
