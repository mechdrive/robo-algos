/// @file test_stanley.cpp
/// @brief GoogleTest suite for Stanley path-tracking controller.

#include "stanley.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>

using namespace rfs::tracking;

TEST(Stanley, CrossTrackErrorDecreases) {
    constexpr int N = 100;
    std::array<StanleyWaypoint, N> path{};
    for (int i = 0; i < N; ++i) {
        path[static_cast<size_t>(i)] = {0.4 * i, 0.0, 0.0};
    }
    StanleyController ctrl(2.0, 1.6, 0.5);
    double x = 0.0, y = -2.5, theta = 0.0;
    int min_idx = 0;
    double cte = 0.0;
    for (int k = 0; k < 150; ++k) {
        const double delta = ctrl.compute_steering(x, y, theta, 4.0, path.data(), N, min_idx, &cte);
        x += 4.0 * std::cos(theta) * 0.05;
        y += 4.0 * std::sin(theta) * 0.05;
        theta = rfs::angle_wrap(theta + (4.0 / 2.0) * std::tan(delta) * 0.05);
    }
    EXPECT_LT(cte, 0.1);
}

TEST(Stanley, ZeroErrorGivesZeroSteer) {
    constexpr std::array<StanleyWaypoint, 5> path{{{0,0,0},{2,0,0},{4,0,0},{6,0,0},{8,0,0}}};
    StanleyController ctrl(2.0);
    int min_idx = 0;
    const double delta = ctrl.compute_steering(0.0, 0.0, 0.0, 3.0, path.data(), 5, min_idx);
    EXPECT_NEAR(delta, 0.0, 1e-9);
}

TEST(Stanley, SteersTowardPath) {
    constexpr std::array<StanleyWaypoint, 5> path{{{0,0,0},{2,0,0},{4,0,0},{6,0,0},{8,0,0}}};
    StanleyController ctrl(2.0);
    int min_idx = 0;
    const double delta = ctrl.compute_steering(0.0, -1.5, 0.0, 3.0, path.data(), 5, min_idx);
    EXPECT_GT(delta, 0.0);
    EXPECT_LE(delta, rfs::deg2rad(35.0) + 1e-12);
}
