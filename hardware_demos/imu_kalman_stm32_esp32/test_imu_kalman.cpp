/// @file test_imu_kalman.cpp
/// @brief Host GoogleTest suite for embedded MPU6050 IMUKalmanFilter.

#include "imu_kalman.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <random>

TEST(IMUKalman, TracksAngleAndRejectsGyroBias) {
    rfs::hardware::IMUKalmanFilter kf;
    std::mt19937 rng(42);
    std::normal_distribution<float> acc_noise(0.0f, 0.08f);
    std::normal_distribution<float> gyro_noise(0.0f, 0.01f);

    const float true_bias = 0.05f;  // rad/s drift
    float true_angle = 0.0f;
    const float dt = 0.01f;
    float err_sum = 0.0f;
    float raw_err_sum = 0.0f;

    for (int k = 0; k < 500; ++k) {
        const float rate_true = 0.4f * std::cos(0.02f * k);
        true_angle += rate_true * dt;
        const float z_acc = true_angle + acc_noise(rng);
        const float z_gyro = rate_true + true_bias + gyro_noise(rng);
        const float est = kf.update(z_acc, z_gyro, dt);
        if (k > 100) {
            err_sum += std::abs(est - true_angle);
            raw_err_sum += std::abs(z_acc - true_angle);
        }
    }
    EXPECT_LT(err_sum, raw_err_sum * 0.5f);
    EXPECT_NEAR(kf.bias(), true_bias, 0.03f);
}
