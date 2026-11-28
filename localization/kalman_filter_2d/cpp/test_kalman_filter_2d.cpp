/// @file test_kalman_filter_2d.cpp
/// @brief GoogleTest suite for 2D constant-velocity Kalman Filter.

#include "kalman_filter_2d.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <random>

using rfs::localization::KalmanFilter2D;

TEST(KalmanFilter2D, ReducesPositionErrorAndKeepsPSD) {
    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 0.65);

    KalmanFilter2D kf(0.1, 0.8, 0.65 * 0.65);
    double raw_err = 0.0;
    double est_err = 0.0;
    for (int k = 0; k < 80; ++k) {
        const double t = k * 0.1;
        const double tx = 1.5 * t;
        const double ty = 2.0 * std::sin(0.5 * t);
        const Eigen::Vector2d z(tx + noise(rng), ty + noise(rng));
        kf.predict();
        const auto est = kf.update(z);
        if (k >= 10) {
            raw_err += std::hypot(z(0) - tx, z(1) - ty);
            est_err += std::hypot(est(0) - tx, est(1) - ty);
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(kf.covariance());
        EXPECT_GT(solver.eigenvalues().minCoeff(), 0.0);
    }
    EXPECT_LT(est_err, raw_err);
}

TEST(KalmanFilter2D, EstimatesConstantVelocity) {
    KalmanFilter2D kf(0.1, 0.05, 0.05);
    for (int k = 0; k < 40; ++k) {
        kf.predict();
        kf.update(Eigen::Vector2d(2.0 * k * 0.1, -1.0 * k * 0.1));
    }
    EXPECT_NEAR(kf.state()(2), 2.0, 0.25);
    EXPECT_NEAR(kf.state()(3), -1.0, 0.25);
}

TEST(KalmanFilter2D, ConvergesFromBadInitialState) {
    KalmanFilter2D kf(0.1, 0.25, 0.5);
    kf.set_state(Eigen::Vector4d(-8.0, 6.0, 0.0, 0.0), Eigen::Matrix4d::Identity() * 10.0);
    for (int k = 0; k < 60; ++k) {
        kf.predict();
        kf.update(Eigen::Vector2d(1.0, 1.0));
    }
    EXPECT_NEAR(kf.state()(0), 1.0, 0.3);
    EXPECT_NEAR(kf.state()(1), 1.0, 0.3);
}
