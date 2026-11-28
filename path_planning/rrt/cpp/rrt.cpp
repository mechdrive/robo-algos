/// @file rrt.cpp
/// @brief Implementation of fixed-capacity 2D RRT planner.

#include "rrt.hpp"

#include <algorithm>
#include <limits>
#include <random>

namespace rfs::planning {

bool segment_circle_free(RRTPoint p1,
                         RRTPoint p2,
                         const CircleObstacle* obstacles,
                         int num_obstacles,
                         double clearance) {
    const double dx = p2.x - p1.x;
    const double dy = p2.y - p1.y;
    const double seg_len_sq = dx * dx + dy * dy;

    for (int i = 0; i < num_obstacles; ++i) {
        const auto& obs = obstacles[i];
        const double eff_r = obs.radius + clearance;
        double dist_sq = 0.0;
        if (seg_len_sq < 1e-12) {
            dist_sq = (p1.x - obs.x) * (p1.x - obs.x) + (p1.y - obs.y) * (p1.y - obs.y);
        } else {
            double t = ((obs.x - p1.x) * dx + (obs.y - p1.y) * dy) / seg_len_sq;
            t = std::clamp(t, 0.0, 1.0);
            const double px = p1.x + t * dx;
            const double py = p1.y + t * dy;
            dist_sq = (px - obs.x) * (px - obs.x) + (py - obs.y) * (py - obs.y);
        }
        if (dist_sq <= eff_r * eff_r) {
            return false;
        }
    }
    return true;
}

RRTResult rrt_plan(RRTPoint start,
                   RRTPoint goal,
                   const CircleObstacle* obstacles,
                   int num_obstacles,
                   double step_size,
                   double goal_sample_rate,
                   int max_iter,
                   unsigned int seed,
                   double clearance) {
    RRTResult result;
    constexpr int MAX_NODES = 2048;
    std::array<RRTNode, MAX_NODES> nodes{};
    int node_count = 0;

    if (!segment_circle_free(start, start, obstacles, num_obstacles, clearance) ||
        !segment_circle_free(goal, goal, obstacles, num_obstacles, clearance)) {
        return result;
    }

    nodes[static_cast<size_t>(node_count++)] = {start.x, start.y, -1};
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni01(0.0, 1.0);
    std::uniform_real_distribution<double> coord(0.0, 12.0);

    const int capped_iter = std::min(max_iter, MAX_NODES - 2);
    for (int iter = 0; iter < capped_iter; ++iter) {
        double rx = goal.x;
        double ry = goal.y;
        if (uni01(rng) >= goal_sample_rate) {
            rx = coord(rng);
            ry = coord(rng);
        }

        int best_idx = 0;
        double best_d2 = std::numeric_limits<double>::infinity();
        for (int i = 0; i < node_count; ++i) {
            const double d2 = (nodes[static_cast<size_t>(i)].x - rx) *
                              (nodes[static_cast<size_t>(i)].x - rx) +
                              (nodes[static_cast<size_t>(i)].y - ry) *
                              (nodes[static_cast<size_t>(i)].y - ry);
            if (d2 < best_d2) {
                best_d2 = d2;
                best_idx = i;
            }
        }

        const double dist = std::sqrt(best_d2);
        if (dist < 1e-9) continue;

        const double scale = std::min(step_size, dist) / dist;
        const RRTPoint nearest{nodes[static_cast<size_t>(best_idx)].x,
                               nodes[static_cast<size_t>(best_idx)].y};
        const RRTPoint next_pt{nearest.x + scale * (rx - nearest.x),
                               nearest.y + scale * (ry - nearest.y)};

        if (!segment_circle_free(nearest, next_pt, obstacles, num_obstacles, clearance)) {
            continue;
        }

        const int new_idx = node_count;
        nodes[static_cast<size_t>(node_count++)] = {next_pt.x, next_pt.y, best_idx};

        const double d_goal = std::hypot(goal.x - next_pt.x, goal.y - next_pt.y);
        if (d_goal <= step_size &&
            segment_circle_free(next_pt, goal, obstacles, num_obstacles, clearance)) {
            const int goal_idx = node_count;
            nodes[static_cast<size_t>(node_count++)] = {goal.x, goal.y, new_idx};

            std::array<RRTPoint, RRTResult::MAX_PATH> rev{};
            int len = 0;
            int cur = goal_idx;
            while (cur != -1 && len < RRTResult::MAX_PATH) {
                rev[static_cast<size_t>(len++)] = {nodes[static_cast<size_t>(cur)].x,
                                                   nodes[static_cast<size_t>(cur)].y};
                cur = nodes[static_cast<size_t>(cur)].parent;
            }
            result.path_length = len;
            for (int i = 0; i < len; ++i) {
                result.path[static_cast<size_t>(i)] = rev[static_cast<size_t>(len - 1 - i)];
            }
            result.nodes_created = node_count;
            result.found = true;
            return result;
        }
    }

    result.nodes_created = node_count;
    return result;
}

}  // namespace rfs::planning
