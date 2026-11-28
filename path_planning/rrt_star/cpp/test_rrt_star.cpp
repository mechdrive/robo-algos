/// @file test_rrt_star.cpp
/// @brief GoogleTest suite for 2D RRT* planner.

#include "rrt_star.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>

using namespace rfs::planning;

TEST(RRTStar, FindsValidPath) {
    constexpr std::array<RRTStarObstacle, 3> obs{{
        {4.0, 4.0, 1.2},
        {7.5, 5.5, 1.3},
        {5.0, 8.0, 1.1},
    }};
    const auto res = rrt_star_plan({1.0, 1.0}, {10.5, 10.5}, obs.data(), 3, 0.8, 2.0, 0.1, 450, 42);
    EXPECT_TRUE(res.found);
    EXPECT_GE(res.path_length, 2);
    for (int i = 0; i + 1 < res.path_length; ++i) {
        EXPECT_TRUE(rrt_star_segment_free(res.path[static_cast<size_t>(i)],
                                          res.path[static_cast<size_t>(i + 1)],
                                          obs.data(), 3, 0.2));
    }
}

TEST(RRTStar, EmptySpaceNearOptimal) {
    const auto res = rrt_star_plan({1.0, 1.0}, {9.0, 7.0}, nullptr, 0, 0.8, 2.5, 0.1, 450, 42);
    EXPECT_TRUE(res.found);
    const double straight = std::hypot(8.0, 6.0);
    EXPECT_LT(res.best_cost, straight * 1.15);
}

TEST(RRTStar, BlockedStartFails) {
    constexpr std::array<RRTStarObstacle, 1> obs{{{1.0, 1.0, 1.0}}};
    const auto res = rrt_star_plan({1.0, 1.0}, {9.0, 9.0}, obs.data(), 1);
    EXPECT_FALSE(res.found);
}
