/// @file stanley.cpp
/// @brief Implementation of Stanley path-tracking controller.

#include "stanley.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rfs::tracking {

StanleyController::StanleyController(double wheelbase, double k_gain, double k_soft, double max_steer)
    : wheelbase_(wheelbase), k_gain_(k_gain), k_soft_(k_soft), max_steer_(max_steer) {}

double StanleyController::compute_steering(double x,
                                           double y,
                                           double theta,
                                           double v,
                                           const StanleyWaypoint* path,
                                           int num_points,
                                           int& in_out_min_idx,
                                           double* out_abs_cte) const {
    if (!path || num_points <= 0) return 0.0;

    const double fx = x + wheelbase_ * std::cos(theta);
    const double fy = y + wheelbase_ * std::sin(theta);

    const int start = std::clamp(in_out_min_idx, 0, num_points - 1);
    int nearest_idx = start;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (int i = start; i < num_points; ++i) {
        const double dx = path[i].x - fx;
        const double dy = path[i].y - fy;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
            best_d2 = d2;
            nearest_idx = i;
        }
    }
    in_out_min_idx = nearest_idx;

    const auto& wp = path[nearest_idx];
    const double heading_err = rfs::angle_wrap(wp.yaw - theta);
    const double dx = fx - wp.x;
    const double dy = fy - wp.y;
    const double cte_signed = std::sin(wp.yaw) * dx - std::cos(wp.yaw) * dy;
    if (out_abs_cte) {
        *out_abs_cte = std::abs(cte_signed);
    }

    const double cte_term = std::atan2(k_gain_ * cte_signed, std::abs(v) + k_soft_);
    const double delta = rfs::angle_wrap(heading_err + cte_term);
    return std::clamp(delta, -max_steer_, max_steer_);
}

}  // namespace rfs::tracking
