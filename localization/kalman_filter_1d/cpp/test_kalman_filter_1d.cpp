/// @file test_kalman_filter_1d.cpp
/// @brief GoogleTest suite for 1D Kalman Filter.

#include "kalman_filter_1d.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <random>

using rfs::localization::KalmanFilter1D;

TEST(KalmanFilter1D, ReducesMeasurementNoise) {
    std::mt19937 rng(42);
    std::normal_distribution<double> proc(0.0, 0.05);
    std::normal_distribution<double> meas(0.0, 0.8);

    KalmanFilter1D kf(0.0, 5.0, 0.01, 0.64);
    double x_true = 0.0;
    double err_meas = 0.0;
    double err_est = 0.0;
    constexpr int N = 100;
    for (int k = 0; k < N; ++k) {
        x_true += 0.1 + proc(rng);
        const double z = x_true + meas(rng);
        kf.predict(0.1);
        const double est = kf.update(z);
        EXPECT_GT(kf.variance(), 0.0);
        if (k >= 10) {
            err_meas += (z - x_true) * (z - x_true);
            err_est += (est - x_true) * (est - x_true);
        }
    }
    EXPECT_LT(err_est, err_meas);
}

TEST(KalmanFilter1D, ConvergesFromBadInitialGuess) {
    KalmanFilter1D kf(-15.0, 10.0, 0.01, 0.5);
    for (int k = 0; k < 40; ++k) {
        kf.predict(0.0);
        kf.update(2.0);
    }
    EXPECT_NEAR(kf.state(), 2.0, 0.25);
}

TEST(KalmanFilter1D, StaticVarianceDecreases) {
    KalmanFilter1D kf(0.0, 10.0, 0.0, 1.0);
    double prev = kf.variance();
    for (int i = 0; i < 5; ++i) {
        kf.predict(0.0);
        kf.update(3.0);
        EXPECT_LT(kf.variance(), prev);
        EXPECT_GT(kf.variance(), 0.0);
        prev = kf.variance();
    }
}
