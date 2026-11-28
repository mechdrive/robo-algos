/// @file main.cpp
/// @brief Demo: PID step response on a first-order plant dx/dt = -a*x + b*u.

#include "pid.hpp"

#include <cstdio>
#include <cmath>
#include <vector>

/// Simulate a first-order plant with the given PID controller.
/// Plant: dx/dt = -a*x + b*u  (Forward Euler integration)
static void simulate(const char* label,
                     rfs::control::PIDController& pid,
                     double setpoint, double x0,
                     double a, double b, double dt,
                     int n_steps)
{
    double x = x0;
    double max_val = x0;
    double final_val = x0;

    std::printf("\n--- %s ---\n", label);
    std::printf("%8s  %10s  %10s\n", "Time", "Output", "Control");
    std::printf("%8s  %10s  %10s\n", "--------", "----------", "----------");

    for (int k = 0; k < n_steps; ++k) {
        double t = k * dt;
        double u = pid.update(setpoint, x);

        // Print at selected time points
        if (k % 100 == 0 || k == n_steps - 1) {
            std::printf("%8.2f  %10.4f  %10.4f\n", t, x, u);
        }

        if (x > max_val) max_val = x;
        final_val = x;

        // Forward Euler step
        double dx = (-a * x + b * u) * dt;
        x += dx;
    }

    double ss_error = std::fabs(setpoint - final_val);
    double overshoot = (max_val > setpoint) ? (max_val - setpoint) : 0.0;

    std::printf("\nSummary:\n");
    std::printf("  Setpoint        : %.4f\n", setpoint);
    std::printf("  Final value     : %.4f\n", final_val);
    std::printf("  Steady-state err: %.6f\n", ss_error);
    std::printf("  Max overshoot   : %.4f (%.1f%%)\n",
                overshoot, (setpoint != 0.0) ? 100.0 * overshoot / setpoint : 0.0);
}

int main() {
    // Plant parameters
    const double a = 1.0;        // dx/dt = -a*x + b*u
    const double b = 1.0;
    const double dt = 0.01;
    const int    n_steps = 1000; // 10 seconds
    const double setpoint = 1.0;
    const double x0 = 0.0;

    std::printf("PID Controller Step Response Demo\n");
    std::printf("Plant: dx/dt = -%.1f*x + %.1f*u\n", a, b);
    std::printf("Setpoint: %.1f, Initial state: %.1f\n", setpoint, x0);
    std::printf("Sample time: %.3f s, Duration: %.1f s\n", dt, n_steps * dt);

    // P-only
    {
        rfs::control::PIDController pid(2.0, 0.0, 0.0, dt);
        simulate("P-only (Kp=2.0)", pid, setpoint, x0, a, b, dt, n_steps);
    }

    // PI
    {
        rfs::control::PIDController pid(2.0, 1.0, 0.0, dt);
        simulate("PI (Kp=2.0, Ki=1.0)", pid, setpoint, x0, a, b, dt, n_steps);
    }

    // PID
    {
        rfs::control::PIDController pid(2.0, 1.0, 0.5, dt);
        simulate("PID (Kp=2.0, Ki=1.0, Kd=0.5)", pid, setpoint, x0, a, b, dt, n_steps);
    }

    return 0;
}
