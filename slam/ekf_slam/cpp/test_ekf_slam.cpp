/// @file test_ekf_slam.cpp
/// @brief GoogleTest suite for 2D EKF-SLAM.

#include "ekf_slam.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <random>

using rfs::slam::EKFSLAM;

TEST(EKFSLAM, BeatsDeadReckoningAndMapsLandmarks) {
    struct LM { double x, y; };
    constexpr std::array<LM, 6> lms{{
        {2.0, 2.5}, {4.0, 4.8}, {0.5, 7.0}, {-3.5, 5.2}, {-4.0, 1.5}, {0.5, -1.2}
    }};

    EKFSLAM<6> slam;
    std::mt19937 rng(42);
    std::normal_distribution<double> nv(0.0, 0.12), nw(0.0, 0.06), nr(0.0, 0.12), nb(0.0, rfs::deg2rad(2.5));

    Eigen::Vector3d x_true(0.0, 0.0, 0.0), x_dr(0.0, 0.0, 0.0);
    double dr_err = 0.0, slam_err = 0.0;

    for (int k = 0; k < 160; ++k) {
        x_true(0) += 1.2 * std::cos(x_true(2)) * 0.1;
        x_true(1) += 1.2 * std::sin(x_true(2)) * 0.1;
        x_true(2) = rfs::angle_wrap(x_true(2) + 0.4 * 0.1);

        const double vn = 1.2 + nv(rng), wn = 0.4 + nw(rng);
        x_dr(0) += vn * std::cos(x_dr(2)) * 0.1;
        x_dr(1) += vn * std::sin(x_dr(2)) * 0.1;
        x_dr(2) = rfs::angle_wrap(x_dr(2) + wn * 0.1);

        slam.predict(vn, wn, 0.1);
        for (int id = 0; id < 6; ++id) {
            const double dx = lms[static_cast<size_t>(id)].x - x_true(0);
            const double dy = lms[static_cast<size_t>(id)].y - x_true(1);
            if (std::hypot(dx, dy) <= 6.5) {
                slam.update(id, std::hypot(dx, dy) + nr(rng),
                            rfs::angle_wrap(std::atan2(dy, dx) - x_true(2) + nb(rng)));
            }
        }
        dr_err += (x_dr.head<2>() - x_true.head<2>()).norm();
        slam_err += (slam.state().head<2>() - x_true.head<2>()).norm();
    }
    EXPECT_LT(slam_err, dr_err);
}

TEST(EKFSLAM, InitializesLandmarkPosition) {
    EKFSLAM<1> slam;
    slam.update(0, 5.0, 0.0);
    EXPECT_NEAR(slam.state()(3), 5.0, 0.1);
    EXPECT_NEAR(slam.state()(4), 0.0, 0.1);
}

TEST(EKFSLAM, CovariancePositiveDefinite) {
    EKFSLAM<2> slam;
    slam.predict(1.0, 0.2, 0.1);
    slam.update(0, 4.0, 0.3);
    slam.update(1, 5.5, -0.4);
    Eigen::SelfAdjointEigenSolver<EKFSLAM<2>::CovMat> eig(slam.covariance());
    EXPECT_GT(eig.eigenvalues().minCoeff(), 0.0);
}
