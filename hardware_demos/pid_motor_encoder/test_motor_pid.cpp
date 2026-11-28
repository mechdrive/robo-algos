/// @file test_motor_pid.cpp
/// @brief Host GoogleTest suite for MotorSpeedController.

#include "motor_pid.hpp"

#include <gtest/gtest.h>

TEST(MotorSpeedPID, TracksTargetAngularSpeed) {
    constexpr int TICKS_PER_REV = 360;
    constexpr double DT = 0.02;
    rfs::hardware::MotorSpeedController ctrl(TICKS_PER_REV, 15.0, 30.0, 0.2, DT, 255.0);

    double omega = 0.0;  // rad/s
    const double target = 12.0;
    for (int k = 0; k < 200; ++k) {
        const long delta_ticks = static_cast<long>(std::llround((omega * DT / 6.283185307179586) * TICKS_PER_REV));
        const double pwm = ctrl.step(target, delta_ticks, DT);
        // First-order motor plant: d(omega)/dt = -3.0*omega + 0.2*pwm
        omega += (-3.0 * omega + 0.2 * pwm) * DT;
    }
    EXPECT_NEAR(omega, target, 0.5);
}
