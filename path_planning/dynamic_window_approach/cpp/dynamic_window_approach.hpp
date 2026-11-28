#pragma once
/// @file dynamic_window_approach.hpp
/// @brief Embedded-friendly Dynamic Window Approach (DWA) local planner.

#include "math_utils.hpp"

#include <array>

namespace rfs::planning {

struct DWAState {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double v = 0.0;
    double omega = 0.0;
};

struct DWAObstacle {
    double x = 0.0;
    double y = 0.0;
};

struct DWAConfig {
    double max_speed = 1.2;
    double min_speed = 0.0;
    double max_yaw_rate = rfs::deg2rad(60.0);
    double max_accel = 1.5;
    double max_dyaw_rate = rfs::deg2rad(120.0);
    double v_resolution = 0.1;
    double yaw_resolution = rfs::deg2rad(5.0);
    double dt = 0.1;
    double predict_time = 2.0;
    double robot_radius = 0.45;
    double to_goal_gain = 1.2;
    double speed_gain = 1.0;
    double obstacle_gain = 1.0;
};

struct DWACommand {
    double v = 0.0;
    double omega = 0.0;
};

DWAState dwa_motion_step(const DWAState& s, double v, double omega, double dt);

DWACommand dwa_control(const DWAState& state,
                       double goal_x,
                       double goal_y,
                       const DWAObstacle* obstacles,
                       int num_obstacles,
                       const DWAConfig& cfg = DWAConfig{});

}  // namespace rfs::planning
