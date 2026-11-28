/// @file test_pure_pursuit.cpp
/// @brief GoogleTest suite for Pure Pursuit controller.

#include "pure_pursuit.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>

using namespace rfs::tracking;

TEST(PurePursuit, CrossTrackErrorDecreases) {
    constexpr int N = 200;
    std::array<Waypoint2D, N> path{};
    for (int i = 0; i < N; ++i) {
        const double x = 40.0 * static_cast<double>(i) / (N - 1);
        path[static_cast<size_t>(i)] = {x, 0.0};
    }
    PurePursuitController ctrl(2.0, 1.8, 0.3);
    double x = 0.0, y = -2.5, theta = 0.0;
    int min_idx = 0;
    for (int k = 0; k < 200; ++k) {
        const double delta = ctrl.compute_steering(x, y, theta, 4.0, path.data(), N, min_idx);
        x += 4.0 * std::cos(theta) * 0.05;
        y += 4.0 * std::sin(theta) * 0.05;
        theta = rfs::angle_wrap(theta + (4.0 / 2.0) * std::tan(delta) * 0.05);
    }
    EXPECT_LT(std::abs(y), 0.25);
}

TEST(PurePursuit, AlignedOnStraightPathGivesZeroSteer) {
    constexpr std::array<Waypoint2D, 10> path{{
        {0,0},{2,0},{4,0},{6,0},{8,0},{10,0},{12,0},{14,0},{16,0},{18,0}
    }};
    PurePursuitController ctrl(2.0, 2.0, 0.0);
    int min_idx = 0;
    const double delta = ctrl.compute_steering(0.0, 0.0, 0.0, 2.0, path.data(), 10, min_idx);
    EXPECT_NEAR(delta, 0.0, 1e-9);
}

TEST(PurePursuit, SteeringIsClamped) {
    constexpr std::array<Waypoint2D, 5> path{{{0,5},{2,5},{4,5},{6,5},{8,5}}};
    const double max_s = rfs::deg2rad(30.0);
    PurePursuitController ctrl(2.0, 1.5, 0.0, max_s);
    int min_idx = 0;
    const double delta = ctrl.compute_steering(0.0, 0.0, 0.0, 2.0, path.data(), 5, min_idx);
    EXPECT_LE(std::abs(delta), max_s + 1e-12);
    EXPECT_GT(delta, 0.0);
}
