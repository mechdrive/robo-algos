#pragma once
/// @file rrt_star.hpp
/// @brief Embedded-friendly 2D RRT* planner with fixed-capacity node pool.

#include <array>

namespace rfs::planning {

struct RRTStarObstacle {
    double x = 0.0;
    double y = 0.0;
    double radius = 0.0;
};

struct RRTStarPoint {
    double x = 0.0;
    double y = 0.0;
};

struct RRTStarNode {
    double x = 0.0;
    double y = 0.0;
    int parent = -1;
    double cost = 0.0;
};

struct RRTStarResult {
    static constexpr int MAX_PATH = 512;
    std::array<RRTStarPoint, MAX_PATH> path{};
    int path_length = 0;
    double best_cost = 0.0;
    int nodes_created = 0;
    bool found = false;
};

bool rrt_star_segment_free(RRTStarPoint p1,
                           RRTStarPoint p2,
                           const RRTStarObstacle* obstacles,
                           int num_obstacles,
                           double clearance = 0.2);

RRTStarResult rrt_star_plan(RRTStarPoint start,
                            RRTStarPoint goal,
                            const RRTStarObstacle* obstacles,
                            int num_obstacles,
                            double step_size = 0.8,
                            double rewire_radius = 2.0,
                            double goal_sample_rate = 0.1,
                            int max_iter = 450,
                            unsigned int seed = 42,
                            double clearance = 0.2);

}  // namespace rfs::planning
