/// @file test_extended_kalman_filter.cpp
/// @brief GoogleTest suite for EKF landmark localization.

#include "extended_kalman_filter.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <random>

using namespace rfs::localization;

TEST(ExtendedKalmanFilter, BeatsDeadReckoningAndStaysPSD) {
    constexpr std::array<Landmark2D, 4> landmarks{{{0.0, 4.0}, {8.0, 4.0}, {8.0, -4.0}, {0.0, -4.0}}};
    std::mt19937 rng(42);
    std::normal_distribution<double> n_v(0.0, 0.12);
    std::normal_distribution<double> n_w(0.0, 0.06);
    std::normal_distribution<double> n_r(0.0, 0.15);
    std::normal_distribution<double> n_b(0.0, rfs::deg2rad(3.0));

    Eigen::Vector3d x_true(0.0, 0.0, 0.0);
    Eigen::Vector3d x_dr(0.0, 0.0, 0.0);
    ExtendedKalmanFilter ekf;
    double dr_err = 0.0;
    double ekf_err = 0.0;

    for (int k = 0; k < 120; ++k) {
        x_true(0) += 1.2 * std::cos(x_true(2)) * 0.1;
        x_true(1) += 1.2 * std::sin(x_true(2)) * 0.1;
        x_true(2) = rfs::angle_wrap(x_true(2) + 0.35 * 0.1);

        const double v_n = 1.2 + n_v(rng);
        const double w_n = 0.35 + n_w(rng);
        x_dr(0) += v_n * std::cos(x_dr(2)) * 0.1;
        x_dr(1) += v_n * std::sin(x_dr(2)) * 0.1;
        x_dr(2) = rfs::angle_wrap(x_dr(2) + w_n * 0.1);

        ekf.predict(v_n, w_n, 0.1);
        for (const auto& lm : landmarks) {
            const double dx = lm.x - x_true(0);
            const double dy = lm.y - x_true(1);
            ekf.update_landmark(std::hypot(dx, dy) + n_r(rng),
                                rfs::angle_wrap(std::atan2(dy, dx) - x_true(2) + n_b(rng)), lm);
        }
        dr_err += (x_dr.head<2>() - x_true.head<2>()).norm();
        ekf_err += (ekf.state().head<2>() - x_true.head<2>()).norm();

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(ekf.covariance());
        EXPECT_GT(eig.eigenvalues().minCoeff(), 0.0);
    }
    EXPECT_LT(ekf_err, dr_err);
}

TEST(ExtendedKalmanFilter, RecoversFromWrongGuess) {
    constexpr std::array<Landmark2D, 4> landmarks{{{0.0, 4.0}, {8.0, 4.0}, {8.0, -4.0}, {0.0, -4.0}}};
    Eigen::Vector3d x_true(1.0, 0.5, 0.2);
    ExtendedKalmanFilter ekf;
    ekf.set_state(Eigen::Vector3d(-3.0, 2.5, 0.6), Eigen::Matrix3d::Identity() * 3.0);

    for (int k = 0; k < 40; ++k) {
        ekf.predict(0.0, 0.0, 0.1);
        for (const auto& lm : landmarks) {
            const double dx = lm.x - x_true(0);
            const double dy = lm.y - x_true(1);
            ekf.update_landmark(std::hypot(dx, dy),
                                rfs::angle_wrap(std::atan2(dy, dx) - x_true(2)), lm);
        }
    }
    EXPECT_LT((ekf.state().head<2>() - x_true.head<2>()).norm(), 0.25);
}

TEST(ExtendedKalmanFilter, BearingWrapAcrossPi) {
    ExtendedKalmanFilter ekf;
    ekf.set_state(Eigen::Vector3d(0.0, 0.0, rfs::PI - 0.05), Eigen::Matrix3d::Identity() * 0.5);
    ekf.update_landmark(5.0, rfs::PI - 0.05, {5.0, 0.0});
    EXPECT_LE(std::abs(ekf.state()(2)), rfs::PI);
    EXPECT_LT(std::abs(std::abs(ekf.state()(2)) - rfs::PI), 0.2);
}
