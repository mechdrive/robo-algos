cmake_minimum_required(VERSION 3.16)
project(rfs_python_bindings LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(pybind11 CONFIG QUIET)
if(pybind11_FOUND)
    pybind11_add_module(_rfs_cpp rfs_bindings.cpp)
    target_link_libraries(_rfs_cpp PRIVATE
        transforms_2d_lib
        fk_lib
        ik2dof
        pid_lib
        kf1d_lib
    )
else()
    message(STATUS "pybind11 not found; skipping _rfs_cpp extension target.")
endif()
