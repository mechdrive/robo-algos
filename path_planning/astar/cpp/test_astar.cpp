/// @file test_astar.cpp
/// @brief GoogleTest suite for A* grid planner.

#include "astar.hpp"
#include "dijkstra.hpp"

#include <cmath>
#include <gtest/gtest.h>

using rfs::GridMap;
using rfs::planning::Heuristic;
using rfs::planning::astar;
using rfs::planning::dijkstra;

TEST(AStar, EuclideanMatchesDijkstraCost) {
    GridMap<20, 20> gm(20, 20, 1.0);
    gm.add_rect_obstacle(5, 0, 5, 13);
    gm.add_rect_obstacle(10, 6, 10, 19);
    gm.add_rect_obstacle(14, 0, 14, 11);

    const auto d_res = dijkstra(gm, {1, 1}, {18, 17}, true);
    const auto a_res = astar(gm, {1, 1}, {18, 17}, Heuristic::Euclidean, true);
    EXPECT_TRUE(a_res.found);
    EXPECT_NEAR(a_res.cost, d_res.cost, 1e-9);
    EXPECT_LE(a_res.explored_count, d_res.explored_count);
}

TEST(AStar, BlockedReturnsNotFound) {
    GridMap<6, 6> gm(6, 6, 1.0);
    gm.add_rect_obstacle(2, 0, 2, 5);
    const auto res = astar(gm, {0, 0}, {5, 5}, Heuristic::Euclidean, true);
    EXPECT_FALSE(res.found);
}

TEST(AStar, PathIsObstacleFree) {
    GridMap<10, 10> gm(10, 10, 1.0);
    gm.add_rect_obstacle(4, 0, 4, 7);
    const auto res = astar(gm, {0, 0}, {9, 9}, Heuristic::Manhattan, false);
    EXPECT_TRUE(res.found);
    for (int i = 0; i < res.length; ++i) {
        EXPECT_TRUE(gm.is_free(res.cells[static_cast<size_t>(i)].x,
                               res.cells[static_cast<size_t>(i)].y));
    }
}
