/// @file dynamic_window_approach.cpp
/// @brief Implementation of embedded-friendly DWA local planner.

#include "dynamic_window_approach.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rfs::planning {

DWAState dwa_motion_step(const DWAState& s, double v, double omega, double dt) {
    DWAState next;
    next.x = s.x + v * std::cos(s.theta) * dt;
    next.y = s.y + v * std::sin(s.theta) * dt;
    next.theta = rfs::angle_wrap(s.theta + omega * dt);
    next.v = v;
    next.omega = omega;
    return next;
}

DWACommand dwa_control(const DWAState& state,
                       double goal_x,
                       double goal_y,
                       const DWAObstacle* obstacles,
                       int num_obstacles,
                       const DWAConfig& cfg) {
    const double v_min = std::max(cfg.min_speed, state.v - cfg.max_accel * cfg.dt);
    const double v_max = std::min(cfg.max_speed, state.v + cfg.max_accel * cfg.dt);
    const double w_min = std::max(-cfg.max_yaw_rate, state.omega - cfg.max_dyaw_rate * cfg.dt);
    const double w_max = std::min(cfg.max_yaw_rate, state.omega + cfg.max_dyaw_rate * cfg.dt);

    const int n_steps = std::max(1, static_cast<int>(std::round(cfg.predict_time / cfg.dt)));

    double best_score = -std::numeric_limits<double>::infinity();
    DWACommand best_cmd{0.0, 0.0};

    for (double v = v_min; v <= v_max + 1e-9; v += cfg.v_resolution) {
        for (double w = w_min; w <= w_max + 1e-9; w += cfg.yaw_resolution) {
            DWAState cur = state;
            double min_obs_dist = std::numeric_limits<double>::infinity();
            bool collision = false;

            for (int k = 0; k < n_steps; ++k) {
                cur = dwa_motion_step(cur, v, w, cfg.dt);
                for (int i = 0; i < num_obstacles; ++i) {
                    const double d = std::hypot(cur.x - obstacles[i].x, cur.y - obstacles[i].y);
                    if (d < min_obs_dist) min_obs_dist = d;
                    if (d <= cfg.robot_radius) {
                        collision = true;
                        break;
                    }
                }
                if (collision) break;
            }
            if (collision) continue;

            const double goal_angle = std::atan2(goal_y - cur.y, goal_x - cur.x);
            const double heading_err = std::abs(rfs::angle_wrap(goal_angle - cur.theta));
            const double heading_score = (rfs::PI - heading_err) / rfs::PI;
            const double obs_score = (num_obstacles > 0) ? (std::min(min_obs_dist, 3.0) / 3.0) : 1.0;
            const double speed_score = v / std::max(cfg.max_speed, 1e-6);

            const double total = cfg.to_goal_gain * heading_score +
                                 cfg.obstacle_gain * obs_score +
                                 cfg.speed_gain * speed_score;
            if (total > best_score) {
                best_score = total;
                best_cmd = {v, w};
            }
        }
    }

    return best_cmd;
}

}  // namespace rfs::planning
