/// @file pure_pursuit.cpp
/// @brief Implementation of Pure Pursuit controller.

#include "pure_pursuit.hpp"

#include <algorithm>
#include <limits>

namespace rfs::tracking {

PurePursuitController::PurePursuitController(double wheelbase,
                                             double lookahead_base,
                                             double lookahead_gain,
                                             double max_steer)
    : wheelbase_(wheelbase),
      lookahead_base_(lookahead_base),
      lookahead_gain_(lookahead_gain),
      max_steer_(max_steer) {}

double PurePursuitController::compute_steering(double x,
                                               double y,
                                               double theta,
                                               double v,
                                               const Waypoint2D* path,
                                               int num_points,
                                               int& in_out_min_idx) const {
    if (!path || num_points <= 0) return 0.0;

    const int start = std::clamp(in_out_min_idx, 0, num_points - 1);
    int nearest_idx = start;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (int i = start; i < num_points; ++i) {
        const double dx = path[i].x - x;
        const double dy = path[i].y - y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
            best_d2 = d2;
            nearest_idx = i;
        }
    }

    const double ld = std::max(0.2, lookahead_base_ + lookahead_gain_ * std::abs(v));
    int target_idx = nearest_idx;
    while (target_idx < num_points - 1) {
        const double d = std::hypot(path[target_idx].x - x, path[target_idx].y - y);
        if (d >= ld) break;
        ++target_idx;
    }
    in_out_min_idx = std::max(0, target_idx - 5);

    const auto& tgt = path[target_idx];
    const double alpha = rfs::angle_wrap(std::atan2(tgt.y - y, tgt.x - x) - theta);
    const double actual_ld = std::max(0.2, std::hypot(tgt.x - x, tgt.y - y));
    const double delta = std::atan2(2.0 * wheelbase_ * std::sin(alpha), actual_ld);
    return std::clamp(delta, -max_steer_, max_steer_);
}

}  // namespace rfs::tracking
