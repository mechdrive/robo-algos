/// @file pid.cpp
/// @brief Implementation of the PID controller.

#include "pid.hpp"

namespace rfs {
namespace control {

PIDController::PIDController(const Config& config)
    : config_(config)
    , integral_(0.0)
    , prev_error_(0.0)
    , first_update_(true)
{
}

PIDController::PIDController(double Kp, double Ki, double Kd, double dt,
                             double output_min, double output_max,
                             double integral_max)
    : integral_(0.0)
    , prev_error_(0.0)
    , first_update_(true)
{
    config_.Kp = Kp;
    config_.Ki = Ki;
    config_.Kd = Kd;
    config_.dt = dt;
    config_.output_min = output_min;
    config_.output_max = output_max;
    config_.integral_max = integral_max;
}

double PIDController::update(double setpoint, double measurement) {
    const double error = setpoint - measurement;

    // --- Proportional term ---
    const double p_term = config_.Kp * error;

    // --- Integral term with anti-windup ---
    integral_ += error * config_.dt;
    integral_ = clamp(integral_, -config_.integral_max, config_.integral_max);
    const double i_term = config_.Ki * integral_;

    // --- Derivative term ---
    double d_term = 0.0;
    if (first_update_) {
        first_update_ = false;
    } else {
        d_term = config_.Kd * (error - prev_error_) / config_.dt;
    }
    prev_error_ = error;

    // --- Total output with saturation ---
    const double output = p_term + i_term + d_term;
    return clamp(output, config_.output_min, config_.output_max);
}

void PIDController::reset() {
    integral_ = 0.0;
    prev_error_ = 0.0;
    first_update_ = true;
}

double PIDController::clamp(double value, double lo, double hi) {
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

}  // namespace control
}  // namespace rfs
