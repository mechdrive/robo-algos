/// @file test_pid.cpp
/// @brief GoogleTest suite for PIDController — mirrors the Python test suite.

#include "pid.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using rfs::control::PIDController;

// ---------------------------------------------------------------------------
// Helper: simulate first-order plant dx/dt = -a*x + b*u
// ---------------------------------------------------------------------------

struct SimResult {
    std::vector<double> t;
    std::vector<double> x;
    std::vector<double> u;
};

static SimResult simulate(PIDController& pid,
                           double setpoint, double x0,
                           double a, double b, double dt,
                           int n_steps)
{
    SimResult res;
    res.t.reserve(n_steps);
    res.x.reserve(n_steps);
    res.u.reserve(n_steps);

    double x = x0;
    for (int k = 0; k < n_steps; ++k) {
        double t = k * dt;
        double u = pid.update(setpoint, x);

        res.t.push_back(t);
        res.x.push_back(x);
        res.u.push_back(u);

        double dx = (-a * x + b * u) * dt;
        x += dx;
    }
    return res;
}

// ---------------------------------------------------------------------------
// Test: P-only reduces error but has residual steady-state error
// ---------------------------------------------------------------------------

TEST(PIDController, P_ReducesError) {
    PIDController pid(2.0, 0.0, 0.0, 0.01);
    auto res = simulate(pid, 1.0, 0.0, 1.0, 1.0, 0.01, 2000);

    double initial_error = std::fabs(1.0 - res.x.front());
    double final_error   = std::fabs(1.0 - res.x.back());

    EXPECT_LT(final_error, initial_error * 0.5)
        << "P-only should significantly reduce error";
    EXPECT_GT(final_error, 0.01)
        << "P-only should still have residual steady-state error";
}

// ---------------------------------------------------------------------------
// Test: PI eliminates steady-state error
// ---------------------------------------------------------------------------

TEST(PIDController, PI_EliminatesSteadyStateError) {
    PIDController pid(2.0, 1.0, 0.0, 0.01);
    auto res = simulate(pid, 1.0, 0.0, 1.0, 1.0, 0.01, 5000);

    double final_error = std::fabs(1.0 - res.x.back());
    EXPECT_LT(final_error, 0.01)
        << "PI should eliminate steady-state error, got " << final_error;
}

// ---------------------------------------------------------------------------
// Test: PID reaches setpoint
// ---------------------------------------------------------------------------

TEST(PIDController, PID_ReachesSetpoint) {
    PIDController pid(2.0, 1.0, 0.5, 0.01);
    auto res = simulate(pid, 1.0, 0.0, 1.0, 1.0, 0.01, 3000);

    double final_error = std::fabs(1.0 - res.x.back());
    EXPECT_LT(final_error, 0.01)
        << "PID should reach setpoint, got error " << final_error;
}

// ---------------------------------------------------------------------------
// Test: Output saturation
// ---------------------------------------------------------------------------

TEST(PIDController, OutputSaturation) {
    PIDController pid(100.0, 0.0, 0.0, 0.01, -5.0, 5.0);

    // Large positive error → clamped to output_max
    double u = pid.update(100.0, 0.0);
    EXPECT_DOUBLE_EQ(u, 5.0) << "Output should be clamped to max";

    pid.reset();

    // Large negative error → clamped to output_min
    u = pid.update(-100.0, 0.0);
    EXPECT_DOUBLE_EQ(u, -5.0) << "Output should be clamped to min";
}

// ---------------------------------------------------------------------------
// Test: Anti-windup clamps integral
// ---------------------------------------------------------------------------

TEST(PIDController, AntiWindup_ClampsIntegral) {
    PIDController pid(0.0, 1.0, 0.0, 0.1,
                      -std::numeric_limits<double>::max(),
                       std::numeric_limits<double>::max(),
                       2.0);  // integral_max = 2.0

    // Apply constant error to saturate integral
    for (int i = 0; i < 1000; ++i) {
        pid.update(10.0, 0.0);
    }

    EXPECT_NEAR(pid.integral(), 2.0, 1e-9)
        << "Integral should be clamped to integral_max";
}

// ---------------------------------------------------------------------------
// Test: Reset clears state
// ---------------------------------------------------------------------------

TEST(PIDController, Reset_ClearsState) {
    PIDController pid(2.0, 1.0, 0.5, 0.01);

    // Build up state
    for (int i = 0; i < 100; ++i) {
        pid.update(1.0, 0.0);
    }

    EXPECT_NE(pid.integral(), 0.0);
    EXPECT_NE(pid.prev_error(), 0.0);

    pid.reset();

    EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
    EXPECT_DOUBLE_EQ(pid.prev_error(), 0.0);
}

TEST(PIDController, Reset_ProducesSameOutput) {
    PIDController pid(2.0, 1.0, 0.5, 0.01);

    // First run
    double u1 = pid.update(1.0, 0.0);

    // Contaminate state
    for (int i = 0; i < 50; ++i) {
        pid.update(5.0, 2.0);
    }

    // Reset and run again
    pid.reset();
    double u2 = pid.update(1.0, 0.0);

    EXPECT_DOUBLE_EQ(u1, u2)
        << "After reset, first output should be identical";
}

// ---------------------------------------------------------------------------
// Test: Zero gains produce zero output
// ---------------------------------------------------------------------------

TEST(PIDController, ZeroGains_ZeroOutput) {
    PIDController pid(0.0, 0.0, 0.0, 0.01);
    double u = pid.update(1.0, 0.0);
    EXPECT_DOUBLE_EQ(u, 0.0) << "Zero gains should give zero output";
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
