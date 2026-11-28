cmake_minimum_required(VERSION 3.16)
project(rfs_benchmarks LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(cpp_benchmarks cpp_benchmarks.cpp)
target_link_libraries(cpp_benchmarks PRIVATE
    transforms_2d_lib
    fk_lib
    ik2dof
    pid_lib
    dijkstra_lib
    astar_lib
    rrt_lib
    dwa_lib
    kf1d_lib
    kf2d_lib
    ekf_lib
    pf_lib
    pure_pursuit_lib
    stanley_lib
    dh_lib
    jacobian_ik_6dof_lib
    ekf_slam_lib
)
