// ESP32 / Arduino sketch combining 2WD encoder odometry with Pure Pursuit tracking.
#include <array>
#include <math.h>
#include "diff_odometry.hpp"
#include "pure_pursuit.hpp"

rfs::hardware::DiffDriveOdometry odom(0.0325, 0.18, 360);
rfs::tracking::PurePursuitController pp(0.18, 0.35, 0.2, 0.6);

constexpr std::array<rfs::tracking::Waypoint2D, 4> waypoints{{
    {0.0, 0.0}, {1.0, 0.0}, {2.0, 1.0}, {3.0, 1.0}
}};
int min_wp_idx = 0;

void setup() {
    Serial.begin(115200);
}

void loop() {
    // Replace with ISR encoder tick deltas and motor driver PWM outputs on hardware.
    const long d_left = 5;
    const long d_right = 5;
    const auto pose = odom.update(d_left, d_right);
    const double v_cmd = 0.3;
    const double delta = pp.compute_steering(
        pose.x, pose.y, pose.theta, v_cmd, waypoints.data(),
        static_cast<int>(waypoints.size()), min_wp_idx);
    const double omega_cmd = (v_cmd / 0.18) * tan(delta);
    const auto wheels = odom.inverse_kinematics(v_cmd, omega_cmd);
    Serial.print(pose.x, 3);
    Serial.print(',');
    Serial.print(wheels.v_left, 3);
    Serial.print(',');
    Serial.println(wheels.v_right, 3);
    delay(20);
}
