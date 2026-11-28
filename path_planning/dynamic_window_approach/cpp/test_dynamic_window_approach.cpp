/// @file test_dynamic_window_approach.cpp
/// @brief GoogleTest suite for Dynamic Window Approach planner.

#include "dynamic_window_approach.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>

using namespace rfs::planning;

TEST(DWA, ReachesGoalSafely) {
    constexpr std::array<DWAObstacle, 5> obs{{
        {2.2, 2.0}, {3.5, 4.5}, {5.0, 3.8}, {5.8, 6.2}, {7.5, 6.8}
    }};
    const DWAConfig cfg;
    DWAState s{0.0, 0.0, rfs::PI / 4.0, 0.0, 0.0};
    for (int k = 0; k < 260; ++k) {
        if (std::hypot(10.0 - s.x, 10.0 - s.y) <= cfg.robot_radius) break;
        const auto cmd = dwa_control(s, 10.0, 10.0, obs.data(), static_cast<int>(obs.size()), cfg);
        s = dwa_motion_step(s, cmd.v, cmd.omega, cfg.dt);
        for (const auto& o : obs) {
            EXPECT_GT(std::hypot(s.x - o.x, s.y - o.y), cfg.robot_radius - 0.05);
        }
    }
    EXPECT_LE(std::hypot(10.0 - s.x, 10.0 - s.y), cfg.robot_radius + 0.2);
}

TEST(DWA, RespectsAccelerationBounds) {
    const DWAConfig cfg;
    const DWAState s{0.0, 0.0, 0.0, 0.2, 0.0};
    const auto cmd = dwa_control(s, 5.0, 0.0, nullptr, 0, cfg);
    EXPECT_LE(cmd.v, 0.2 + cfg.max_accel * cfg.dt + 1e-9);
    EXPECT_GE(cmd.v, 0.2 - cfg.max_accel * cfg.dt - 1e-9);
}

TEST(DWA, TurnsAwayFromObstacleAhead) {
    const DWAConfig cfg;
    const DWAState s{0.0, 0.0, 0.0, 0.8, 0.0};
    constexpr std::array<DWAObstacle, 1> obs{{{1.2, 0.0}}};
    const auto cmd = dwa_control(s, 5.0, 0.0, obs.data(), 1, cfg);
    EXPECT_TRUE(std::abs(cmd.omega) > 1e-3 || cmd.v < 0.8);
}
