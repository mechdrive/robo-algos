/// @file test_dh_parameters.cpp
/// @brief GoogleTest suite for DH parameters forward kinematics.

#include "dh_parameters.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>

using namespace rfs::kinematics;

TEST(DHParameters, Matches2DOFPlanarFK) {
    const double L1 = 1.2, L2 = 0.7, q1 = 0.4, q2 = -0.6;
    const std::array<DHParam, 2> table{{{L1, 0.0, 0.0, q1}, {L2, 0.0, 0.0, q2}}};
    const auto frames = forward_kinematics_dh(table);
    EXPECT_NEAR(frames[2](0, 3), L1 * std::cos(q1) + L2 * std::cos(q1 + q2), 1e-10);
    EXPECT_NEAR(frames[2](1, 3), L1 * std::sin(q1) + L2 * std::sin(q1 + q2), 1e-10);
    EXPECT_NEAR(frames[2](2, 3), 0.0, 1e-10);
}

TEST(DHParameters, ValidSE3Matrix) {
    const Eigen::Matrix4d T = dh_transform({0.3, 1.0, 0.25, -0.7});
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    EXPECT_LT((R.transpose() * R - Eigen::Matrix3d::Identity()).norm(), 1e-10);
    EXPECT_NEAR(R.determinant(), 1.0, 1e-10);
}
