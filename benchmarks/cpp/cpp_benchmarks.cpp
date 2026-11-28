/// @file cpp_benchmarks.cpp
/// @brief High-resolution C++17 benchmark runner across core algorithms.

#include "astar.hpp"
#include "dh_parameters.hpp"
#include "dijkstra.hpp"
#include "dynamic_window_approach.hpp"
#include "ekf_slam.hpp"
#include "extended_kalman_filter.hpp"
#include "forward_kinematics.hpp"
#include "inverse_kinematics.hpp"
#include "jacobian_ik_6dof.hpp"
#include "kalman_filter_1d.hpp"
#include "kalman_filter_2d.hpp"
#include "particle_filter.hpp"
#include "pid.hpp"
#include "pure_pursuit.hpp"
#include "rrt.hpp"
#include "stanley.hpp"
#include "transforms_2d.hpp"

#include <array>
#include <chrono>
#include <cstdio>

namespace {

template <typename Fn>
double measure_ms(Fn&& fn, int iters) {
    fn();
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < iters; ++i) {
        fn();
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double us = static_cast<double>(
        std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count());
    return (us / 1000.0) / static_cast<double>(iters);
}

volatile double sink = 0.0;

}  // namespace

int main() {
    std::printf("algorithm,cpp_ms\n");

    std::printf("transforms_2d,%.6f\n", measure_ms([]() {
        auto T1 = rfs::kinematics::homogeneous_transform_2d(0.7, 1.0, 2.0);
        auto T2 = rfs::kinematics::homogeneous_transform_2d(-0.4, 0.5, -1.0);
        auto out = rfs::kinematics::compose_transforms(T1, rfs::kinematics::inverse_transform_2d(T2));
        sink += out(0, 2);
    }, 5000));

    std::printf("forward_kinematics_2dof,%.6f\n", measure_ms([]() {
        auto pts = rfs::kinematics::forward_kinematics(0.5, 0.7, 1.0, 0.8);
        sink += pts.end_effector.x;
    }, 10000));

    std::printf("inverse_kinematics_2dof,%.6f\n", measure_ms([]() {
        auto sol = rfs::kinematics::inverse_kinematics(1.2, 0.6, 1.0, 0.8);
        sink += sol.elbow_up.q1;
    }, 5000));

    std::printf("pid_200_steps,%.6f\n", measure_ms([]() {
        rfs::control::PIDController pid(2.0, 1.0, 0.5, 0.01);
        double x = 0.0;
        for (int k = 0; k < 200; ++k) {
            double u = pid.update(1.0, x);
            x += (-x + u) * 0.01;
        }
        sink += x;
    }, 1000));

    rfs::GridMap<20, 20> gm(20, 20, 1.0);
    gm.add_rect_obstacle(5, 0, 5, 13);
    gm.add_rect_obstacle(10, 6, 10, 19);
    gm.add_rect_obstacle(14, 0, 14, 11);

    std::printf("dijkstra_20x20,%.6f\n", measure_ms([&]() {
        auto res = rfs::planning::dijkstra(gm, {1, 1}, {18, 17}, true);
        sink += res.cost;
    }, 200));

    std::printf("astar_20x20,%.6f\n", measure_ms([&]() {
        auto res = rfs::planning::astar(gm, {1, 1}, {18, 17}, rfs::planning::Heuristic::Euclidean, true);
        sink += res.cost;
    }, 400));

    std::printf("kalman_filter_1d_80,%.6f\n", measure_ms([]() {
        rfs::localization::KalmanFilter1D kf(-4.0, 10.0, 0.0025, 0.64);
        for (int k = 0; k < 80; ++k) {
            kf.predict(0.1);
            sink += kf.update(0.1 * k);
        }
    }, 1000));

    std::printf("kalman_filter_2d_80,%.6f\n", measure_ms([]() {
        rfs::localization::KalmanFilter2D kf(0.1, 0.8, 0.42);
        for (int k = 0; k < 80; ++k) {
            kf.predict();
            sink += kf.update(Eigen::Vector2d(0.15 * k, 0.0))(0);
        }
    }, 500));

    std::printf("jacobian_ik_6dof,%.6f\n", measure_ms([]() {
        rfs::kinematics::Vec6d qt;
        qt << 0.4, 0.6, -0.5, 0.3, 0.7, -0.2;
        const auto T = rfs::kinematics::forward_kinematics_dh(
            rfs::kinematics::default_6dof_table(qt))[6];
        rfs::kinematics::Vec6d qi;
        qi << 0.1, 0.35, -0.25, 0.0, 0.4, 0.0;
        sink += rfs::kinematics::jacobian_ik_6dof(T, qi, 0.05, 60).error_norm;
    }, 200));

    return 0;
}
