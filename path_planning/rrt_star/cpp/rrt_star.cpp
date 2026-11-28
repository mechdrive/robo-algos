/// @file rrt_star.cpp
/// @brief Fixed-capacity C++17 implementation of RRT* with neighborhood rewiring.

#include "rrt_star.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace rfs::planning {

namespace {

constexpr int MAX_STAR_NODES = 1024;

void propagate_costs(std::array<RRTStarNode, MAX_STAR_NODES>& nodes, int node_count, int root_idx) {
    // Iterative relaxation pass bounded by tree depth (no dynamic allocation).
    std::array<int, MAX_STAR_NODES> stack{};
    int sp = 0;
    stack[static_cast<size_t>(sp++)] = root_idx;
    while (sp > 0) {
        const int cur = stack[--sp];
        for (int i = 0; i < node_count; ++i) {
            if (nodes[static_cast<size_t>(i)].parent == cur) {
                const double step = std::hypot(
                    nodes[static_cast<size_t>(i)].x - nodes[static_cast<size_t>(cur)].x,
                    nodes[static_cast<size_t>(i)].y - nodes[static_cast<size_t>(cur)].y);
                nodes[static_cast<size_t>(i)].cost = nodes[static_cast<size_t>(cur)].cost + step;
                if (sp < MAX_STAR_NODES) {
                    stack[static_cast<size_t>(sp++)] = i;
                }
            }
        }
    }
}

}  // namespace

bool rrt_star_segment_free(RRTStarPoint p1,
                           RRTStarPoint p2,
                           const RRTStarObstacle* obstacles,
                           int num_obstacles,
                           double clearance) {
    const double dx = p2.x - p1.x;
    const double dy = p2.y - p1.y;
    const double seg_len_sq = dx * dx + dy * dy;

    for (int i = 0; i < num_obstacles; ++i) {
        const auto& obs = obstacles[i];
        const double eff_r = obs.radius + clearance;
        double d2 = 0.0;
        if (seg_len_sq < 1e-12) {
            d2 = (p1.x - obs.x) * (p1.x - obs.x) + (p1.y - obs.y) * (p1.y - obs.y);
        } else {
            double t = ((obs.x - p1.x) * dx + (obs.y - p1.y) * dy) / seg_len_sq;
            t = std::clamp(t, 0.0, 1.0);
            const double px = p1.x + t * dx;
            const double py = p1.y + t * dy;
            d2 = (px - obs.x) * (px - obs.x) + (py - obs.y) * (py - obs.y);
        }
        if (d2 <= eff_r * eff_r) {
            return false;
        }
    }
    return true;
}

RRTStarResult rrt_star_plan(RRTStarPoint start,
                            RRTStarPoint goal,
                            const RRTStarObstacle* obstacles,
                            int num_obstacles,
                            double step_size,
                            double rewire_radius,
                            double goal_sample_rate,
                            int max_iter,
                            unsigned int seed,
                            double clearance) {
    RRTStarResult result;
    result.best_cost = std::numeric_limits<double>::infinity();

    if (!rrt_star_segment_free(start, start, obstacles, num_obstacles, clearance) ||
        !rrt_star_segment_free(goal, goal, obstacles, num_obstacles, clearance)) {
        return result;
    }

    std::array<RRTStarNode, MAX_STAR_NODES> nodes{};
    int node_count = 0;
    nodes[static_cast<size_t>(node_count++)] = {start.x, start.y, -1, 0.0};

    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni01(0.0, 1.0);
    std::uniform_real_distribution<double> coord(0.0, 12.0);

    int best_goal_idx = -1;
    const int capped_iter = std::min(max_iter, MAX_STAR_NODES - 2);

    for (int iter = 0; iter < capped_iter; ++iter) {
        double rx = goal.x;
        double ry = goal.y;
        if (uni01(rng) >= goal_sample_rate) {
            rx = coord(rng);
            ry = coord(rng);
        }

        int nearest_idx = 0;
        double best_d2 = std::numeric_limits<double>::infinity();
        for (int i = 0; i < node_count; ++i) {
            const double d2 = (nodes[static_cast<size_t>(i)].x - rx) *
                              (nodes[static_cast<size_t>(i)].x - rx) +
                              (nodes[static_cast<size_t>(i)].y - ry) *
                              (nodes[static_cast<size_t>(i)].y - ry);
            if (d2 < best_d2) {
                best_d2 = d2;
                nearest_idx = i;
            }
        }

        const double dist = std::sqrt(best_d2);
        if (dist < 1e-9) continue;

        const double scale = std::min(step_size, dist) / dist;
        const RRTStarPoint nearest{nodes[static_cast<size_t>(nearest_idx)].x,
                                   nodes[static_cast<size_t>(nearest_idx)].y};
        const RRTStarPoint new_pt{nearest.x + scale * (rx - nearest.x),
                                  nearest.y + scale * (ry - nearest.y)};

        if (!rrt_star_segment_free(nearest, new_pt, obstacles, num_obstacles, clearance)) {
            continue;
        }

        const double adaptive_r = std::min(
            rewire_radius,
            std::max(step_size * 1.2,
                     6.0 * std::sqrt(std::log(node_count + 1.0) / (node_count + 1.0))));

        std::array<int, MAX_STAR_NODES> near_ids{};
        int near_count = 0;
        for (int i = 0; i < node_count; ++i) {
            const double d = std::hypot(nodes[static_cast<size_t>(i)].x - new_pt.x,
                                        nodes[static_cast<size_t>(i)].y - new_pt.y);
            if (d <= adaptive_r) {
                near_ids[static_cast<size_t>(near_count++)] = i;
            }
        }

        int best_parent = nearest_idx;
        double min_cost = nodes[static_cast<size_t>(nearest_idx)].cost +
                          std::hypot(new_pt.x - nearest.x, new_pt.y - nearest.y);

        for (int k = 0; k < near_count; ++k) {
            const int nid = near_ids[static_cast<size_t>(k)];
            const RRTStarPoint np{nodes[static_cast<size_t>(nid)].x,
                                  nodes[static_cast<size_t>(nid)].y};
            const double cand = nodes[static_cast<size_t>(nid)].cost +
                                std::hypot(new_pt.x - np.x, new_pt.y - np.y);
            if (cand < min_cost &&
                rrt_star_segment_free(np, new_pt, obstacles, num_obstacles, clearance)) {
                min_cost = cand;
                best_parent = nid;
            }
        }

        if (node_count >= MAX_STAR_NODES - 1) break;
        const int new_idx = node_count;
        nodes[static_cast<size_t>(node_count++)] = {new_pt.x, new_pt.y, best_parent, min_cost};

        for (int k = 0; k < near_count; ++k) {
            const int nid = near_ids[static_cast<size_t>(k)];
            if (nid == best_parent) continue;
            const RRTStarPoint np{nodes[static_cast<size_t>(nid)].x,
                                  nodes[static_cast<size_t>(nid)].y};
            const double via_new = min_cost + std::hypot(np.x - new_pt.x, np.y - new_pt.y);
            if (via_new + 1e-9 < nodes[static_cast<size_t>(nid)].cost &&
                rrt_star_segment_free(new_pt, np, obstacles, num_obstacles, clearance)) {
                nodes[static_cast<size_t>(nid)].parent = new_idx;
                nodes[static_cast<size_t>(nid)].cost = via_new;
                propagate_costs(nodes, node_count, nid);
            }
        }

        const double d_goal = std::hypot(goal.x - new_pt.x, goal.y - new_pt.y);
        if (d_goal <= step_size * 1.5 &&
            rrt_star_segment_free(new_pt, goal, obstacles, num_obstacles, clearance)) {
            const double total_cost = min_cost + d_goal;
            if (best_goal_idx == -1 && node_count < MAX_STAR_NODES) {
                best_goal_idx = node_count;
                nodes[static_cast<size_t>(node_count++)] = {goal.x, goal.y, new_idx, total_cost};
            } else if (best_goal_idx != -1 &&
                       total_cost < nodes[static_cast<size_t>(best_goal_idx)].cost) {
                nodes[static_cast<size_t>(best_goal_idx)].parent = new_idx;
                nodes[static_cast<size_t>(best_goal_idx)].cost = total_cost;
            }
        }
    }

    result.nodes_created = node_count;
    if (best_goal_idx == -1) {
        return result;
    }

    result.found = true;
    result.best_cost = nodes[static_cast<size_t>(best_goal_idx)].cost;
    std::array<RRTStarPoint, RRTStarResult::MAX_PATH> rev{};
    int len = 0;
    int cur = best_goal_idx;
    while (cur != -1 && len < RRTStarResult::MAX_PATH) {
        rev[static_cast<size_t>(len++)] = {nodes[static_cast<size_t>(cur)].x,
                                           nodes[static_cast<size_t>(cur)].y};
        cur = nodes[static_cast<size_t>(cur)].parent;
    }
    result.path_length = len;
    for (int i = 0; i < len; ++i) {
        result.path[static_cast<size_t>(i)] = rev[static_cast<size_t>(len - 1 - i)];
    }
    return result;
}

}  // namespace rfs::planning
