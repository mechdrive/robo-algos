/// @file main.cpp
/// @brief Demo comparing Euclidean vs Manhattan A* on a 20x20 map.

#include "astar.hpp"

#include <cstdio>

int main() {
    rfs::GridMap<20, 20> gm(20, 20, 1.0);
    gm.add_rect_obstacle(5, 0, 5, 13);
    gm.add_rect_obstacle(10, 6, 10, 19);
    gm.add_rect_obstacle(14, 0, 14, 11);

    const auto res_e = rfs::planning::astar(
        gm, {1, 1}, {18, 17}, rfs::planning::Heuristic::Euclidean, true);
    const auto res_m = rfs::planning::astar(
        gm, {1, 1}, {18, 17}, rfs::planning::Heuristic::Manhattan, true);

    std::printf("A* Euclidean: found=%s cost=%.4f explored=%d\n",
                res_e.found ? "true" : "false", res_e.cost, res_e.explored_count);
    std::printf("A* Manhattan: found=%s cost=%.4f explored=%d\n",
                res_m.found ? "true" : "false", res_m.cost, res_m.explored_count);
    return (res_e.found && res_m.found) ? 0 : 1;
}
