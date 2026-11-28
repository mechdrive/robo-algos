/// @file test_diff_odometry.cpp
/// @brief Host GoogleTest suite for 2WD differential odometry and wheel mixer.

#include "diff_odometry.hpp"

#include <cmath>
#include <gtest/gtest.h>

TEST(DiffOdometry, StraightLineIntegration) {
    rfs::hardware::DiffDriveOdometry odom(0.05, 0.20, 1000);
    // One full wheel revolution -> distance = 2*pi*0.05
    const auto pose = odom.update(1000, 1000);
    EXPECT_NEAR(pose.x, 2.0 * rfs::PI * 0.05, 1e-9);
    EXPECT_NEAR(pose.y, 0.0, 1e-9);
    EXPECT_NEAR(pose.theta, 0.0, 1e-9);
}

TEST(DiffOdometry, PureInPlaceRotation) {
    rfs::hardware::DiffDriveOdometry odom(0.05, 0.20, 1000);
    const auto pose = odom.update(-250, 250);
    EXPECT_NEAR(pose.x, 0.0, 1e-9);
    EXPECT_NEAR(pose.y, 0.0, 1e-9);
    EXPECT_GT(pose.theta, 0.0);
}

TEST(DiffOdometry, InverseKinematicsMixer) {
    rfs::hardware::DiffDriveOdometry odom(0.05, 0.20, 1000);
    const auto w = odom.inverse_kinematics(0.5, 1.0);
    EXPECT_NEAR(w.v_left, 0.4, 1e-9);
    EXPECT_NEAR(w.v_right, 0.6, 1e-9);
}
