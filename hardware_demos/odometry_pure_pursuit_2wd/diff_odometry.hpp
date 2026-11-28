#pragma once
/// @file diff_odometry.hpp
/// @brief Embedded 2WD differential-drive odometry and unicycle-to-wheel mixer.

#include "math_utils.hpp"

#include <cmath>

namespace rfs::hardware {

struct WheelVelocities {
    double v_left = 0.0;
    double v_right = 0.0;
};

class DiffDriveOdometry {
public:
    DiffDriveOdometry(double wheel_radius_m, double track_width_m, int ticks_per_rev)
        : wheel_radius_(wheel_radius_m),
          track_width_(track_width_m),
          meters_per_tick_((2.0 * rfs::PI * wheel_radius_m) / static_cast<double>(ticks_per_rev)) {}

    rfs::Pose2D update(long delta_left_ticks, long delta_right_ticks) {
        const double ds_l = static_cast<double>(delta_left_ticks) * meters_per_tick_;
        const double ds_r = static_cast<double>(delta_right_ticks) * meters_per_tick_;
        const double ds = 0.5 * (ds_l + ds_r);
        const double dtheta = (ds_r - ds_l) / track_width_;

        const double mid_theta = pose_.theta + 0.5 * dtheta;
        pose_.x += ds * std::cos(mid_theta);
        pose_.y += ds * std::sin(mid_theta);
        pose_.theta = rfs::angle_wrap(pose_.theta + dtheta);
        return pose_;
    }

    WheelVelocities inverse_kinematics(double v, double omega) const {
        return {
            v - 0.5 * omega * track_width_,
            v + 0.5 * omega * track_width_
        };
    }

    const rfs::Pose2D& pose() const { return pose_; }

private:
    double wheel_radius_;
    double track_width_;
    double meters_per_tick_;
    rfs::Pose2D pose_{0.0, 0.0, 0.0};
};

}  // namespace rfs::hardware
