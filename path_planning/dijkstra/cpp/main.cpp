/// @file main.cpp
/// @brief Demo for Dijkstra shortest-path grid planner.

#include "dijkstra.hpp"

#include <cstdio>

int main() {
    rfs::GridMap<20, 20> gm(20, 20, 1.0);
    gm.add_rect_obstacle(5, 0, 5, 13);
    gm.add_rect_obstacle(10, 6, 10, 19);
    gm.add_rect_obstacle(14, 0, 14, 11);

    const auto res = rfs::planning::dijkstra(gm, {1, 1}, {18, 17}, true);
    std::printf("Dijkstra Demo: found=%s, length=%d, cost=%.4f, explored=%d\n",
                res.found ? "true" : "false", res.length, res.cost, res.explored_count);
    return res.found ? 0 : 1;
}
