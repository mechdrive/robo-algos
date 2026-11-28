/// @file test_rrt.cpp
/// @brief GoogleTest suite for 2D RRT planner.

#include "rrt.hpp"

#include <array>
#include <gtest/gtest.h>

using namespace rfs::planning;

TEST(RRT, FindsCollisionFreePath) {
    constexpr std::array<CircleObstacle, 3> obs{{
        {4.0, 4.0, 1.2},
        {7.5, 5.5, 1.3},
        {5.0, 8.0, 1.1},
    }};
    const auto res = rrt_plan({1.0, 1.0}, {10.5, 10.5}, obs.data(), 3, 0.6, 0.1, 1500, 42);
    EXPECT_TRUE(res.found);
    EXPECT_GE(res.path_length, 2);
    for (int i = 0; i + 1 < res.path_length; ++i) {
        EXPECT_TRUE(segment_circle_free(res.path[static_cast<size_t>(i)],
                                        res.path[static_cast<size_t>(i + 1)],
                                        obs.data(), 3, 0.2));
    }
}

TEST(RRT, DeterministicSeed) {
    constexpr std::array<CircleObstacle, 1> obs{{{5.0, 5.0, 1.0}}};
    const auto r1 = rrt_plan({1.0, 1.0}, {9.0, 9.0}, obs.data(), 1, 0.6, 0.1, 1000, 99);
    const auto r2 = rrt_plan({1.0, 1.0}, {9.0, 9.0}, obs.data(), 1, 0.6, 0.1, 1000, 99);
    EXPECT_EQ(r1.found, r2.found);
    EXPECT_EQ(r1.path_length, r2.path_length);
}

TEST(RRT, BlockedStartFails) {
    constexpr std::array<CircleObstacle, 1> obs{{{1.0, 1.0, 1.0}}};
    const auto res = rrt_plan({1.0, 1.0}, {9.0, 9.0}, obs.data(), 1);
    EXPECT_FALSE(res.found);
}
