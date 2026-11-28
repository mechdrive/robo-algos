#ifndef RFS_CONTROL_PID_HPP
#define RFS_CONTROL_PID_HPP

/// @file pid.hpp
/// @brief Embedded-friendly PID controller with anti-windup and output saturation.
///
/// No dynamic memory allocation. All state is stored in fixed-size members.
/// Safe for use in bare-metal and RTOS environments.

#include <limits>

namespace rfs {
namespace control {

/// @brief Discrete PID controller with anti-windup and output saturation.
///
/// Implements the positional PID control law:
///   u[k] = Kp * e[k] + Ki * I[k] + Kd * (e[k] - e[k-1]) / dt
///
/// Features:
/// - Integral clamping (anti-windup)
/// - Output saturation
/// - No dynamic allocation (embedded-friendly)
class PIDController {
public:
    /// @brief Configuration parameters for the PID controller.
    struct Config {
        double Kp = 0.0;           ///< Proportional gain
        double Ki = 0.0;           ///< Integral gain
        double Kd = 0.0;           ///< Derivative gain
        double dt = 0.01;          ///< Sample time (seconds, must be > 0)
        double output_min = -std::numeric_limits<double>::max();  ///< Output lower bound
        double output_max =  std::numeric_limits<double>::max();  ///< Output upper bound
        double integral_max = std::numeric_limits<double>::max(); ///< Integral clamp magnitude
    };

    /// @brief Construct a PID controller with the given configuration.
    /// @param config Controller parameters.
    explicit PIDController(const Config& config);

    /// @brief Construct a PID controller with individual parameters.
    PIDController(double Kp, double Ki, double Kd, double dt,
                  double output_min = -std::numeric_limits<double>::max(),
                  double output_max =  std::numeric_limits<double>::max(),
                  double integral_max = std::numeric_limits<double>::max());

    /// @brief Compute the PID control output.
    /// @param setpoint Desired value.
    /// @param measurement Current measured value.
    /// @return Control output, clamped to [output_min, output_max].
    double update(double setpoint, double measurement);

    /// @brief Reset all internal state (integral, previous error, first-update flag).
    void reset();

    // --- Accessors ---

    double integral() const { return integral_; }
    double prev_error() const { return prev_error_; }
    const Config& config() const { return config_; }

private:
    Config config_;

    double integral_;     ///< Integral accumulator
    double prev_error_;   ///< Previous error (for derivative)
    bool   first_update_; ///< True until the first update() call

    /// @brief Clamp a value to [lo, hi].
    static double clamp(double value, double lo, double hi);
};

}  // namespace control
}  // namespace rfs

#endif  // RFS_CONTROL_PID_HPP
