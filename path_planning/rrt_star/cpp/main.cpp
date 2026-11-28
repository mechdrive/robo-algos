/// @file main.cpp
/// @brief Demo for fixed-seed 2D RRT* planner.

#include "rrt_star.hpp"

#include <array>
#include <cstdio>

int main() {
    constexpr std::array<rfs::planning::RRTStarObstacle, 5> obstacles{{
        {4.0, 4.0, 1.3},
        {4.5, 8.0, 1.2},
        {7.5, 5.5, 1.4},
        {8.0, 9.0, 1.0},
        {6.0, 2.0, 0.9},
    }};
    const auto res = rfs::planning::rrt_star_plan(
        {1.0, 1.0}, {10.5, 10.5}, obstacles.data(), static_cast<int>(obstacles.size()));
    std::printf("RRT* Demo: found=%s, cost=%.4f, path_len=%d, nodes=%d\n",
                res.found ? "true" : "false", res.best_cost, res.path_length, res.nodes_created);
    return res.found ? 0 : 1;
}
