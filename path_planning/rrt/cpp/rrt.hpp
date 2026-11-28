#pragma once
/// @file rrt.hpp
/// @brief Embedded-friendly 2D RRT planner using fixed-capacity node pool.

#include <array>
#include <cmath>

namespace rfs::planning {

struct CircleObstacle {
    double x = 0.0;
    double y = 0.0;
    double radius = 0.0;
};

struct RRTPoint {
    double x = 0.0;
    double y = 0.0;
};

struct RRTNode {
    double x = 0.0;
    double y = 0.0;
    int parent = -1;
};

struct RRTResult {
    static constexpr int MAX_PATH = 512;
    std::array<RRTPoint, MAX_PATH> path{};
    int path_length = 0;
    int nodes_created = 0;
    bool found = false;
};

bool segment_circle_free(RRTPoint p1,
                         RRTPoint p2,
                         const CircleObstacle* obstacles,
                         int num_obstacles,
                         double clearance = 0.2);

RRTResult rrt_plan(RRTPoint start,
                   RRTPoint goal,
                   const CircleObstacle* obstacles,
                   int num_obstacles,
                   double step_size = 0.6,
                   double goal_sample_rate = 0.1,
                   int max_iter = 1500,
                   unsigned int seed = 42,
                   double clearance = 0.2);

}  // namespace rfs::planning
