#pragma once
/// @file motor_pid.hpp
/// @brief Encoder tick-to-speed conversion + embedded PID motor controller.

#include "pid.hpp"

namespace rfs::hardware {

class MotorSpeedController {
public:
    MotorSpeedController(int ticks_per_rev,
                         double Kp,
                         double Ki,
                         double Kd,
                         double dt,
                         double max_pwm = 255.0)
        : ticks_per_rev_(ticks_per_rev),
          pid_(Kp, Ki, Kd, dt, 0.0, max_pwm, 100.0) {}

    double ticks_to_rad_s(long delta_ticks, double dt) const {
        constexpr double TWO_PI = 6.28318530717958647692;
        return (static_cast<double>(delta_ticks) / static_cast<double>(ticks_per_rev_)) * TWO_PI / dt;
    }

    double step(double target_rad_s, long delta_ticks, double dt) {
        last_speed_rad_s_ = ticks_to_rad_s(delta_ticks, dt);
        return pid_.update(target_rad_s, last_speed_rad_s_);
    }

    double last_speed_rad_s() const { return last_speed_rad_s_; }
    void reset() { pid_.reset(); last_speed_rad_s_ = 0.0; }

private:
    int ticks_per_rev_;
    rfs::control::PIDController pid_;
    double last_speed_rad_s_ = 0.0;
};

}  // namespace rfs::hardware
