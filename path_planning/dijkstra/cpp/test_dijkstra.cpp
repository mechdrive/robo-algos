/// @file test_dijkstra.cpp
/// @brief GoogleTest suite for embedded-friendly Dijkstra planner.

#include "dijkstra.hpp"

#include <cmath>
#include <gtest/gtest.h>

using rfs::GridMap;
using rfs::planning::dijkstra;

TEST(Dijkstra, EmptyGridDiagonalCost) {
    GridMap<5, 5> gm(5, 5, 1.0);
    const auto res = dijkstra(gm, {0, 0}, {4, 4}, true);
    EXPECT_TRUE(res.found);
    EXPECT_NEAR(res.cost, 4.0 * std::sqrt(2.0), 1e-9);
    EXPECT_EQ(res.cells[0].x, 0);
    EXPECT_EQ(res.cells[res.length - 1].x, 4);
}

TEST(Dijkstra, AvoidsObstacles) {
    GridMap<20, 20> gm(20, 20, 1.0);
    gm.add_rect_obstacle(5, 0, 5, 13);
    gm.add_rect_obstacle(10, 6, 10, 19);
    const auto res = dijkstra(gm, {1, 1}, {18, 17}, true);
    EXPECT_TRUE(res.found);
    for (int i = 0; i < res.length; ++i) {
        EXPECT_TRUE(gm.is_free(res.cells[static_cast<size_t>(i)].x,
                               res.cells[static_cast<size_t>(i)].y));
    }
}

TEST(Dijkstra, BlockedGoalReturnsNotFound) {
    GridMap<6, 6> gm(6, 6, 1.0);
    gm.add_rect_obstacle(3, 0, 3, 5);
    const auto res = dijkstra(gm, {0, 0}, {5, 5}, true);
    EXPECT_FALSE(res.found);
}
