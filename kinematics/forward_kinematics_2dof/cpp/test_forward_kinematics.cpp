/// @file test_forward_kinematics.cpp
/// @brief Google Test suite for the 2-DOF planar FK.

#include "forward_kinematics.hpp"

#include <cmath>
#include <gtest/gtest.h>

namespace fk = rfs::kinematics;

static constexpr double TOL = 1e-9;
static constexpr double PI  = 3.14159265358979323846;

// Test 1: q1=0, q2=0 → arm along +x, EE at (L1+L2, 0)
TEST(ForwardKinematics, ZeroAngles) {
    auto pts = fk::forward_kinematics(0.0, 0.0, 1.0, 1.0);
    EXPECT_NEAR(pts.base.x, 0.0, TOL);
    EXPECT_NEAR(pts.base.y, 0.0, TOL);
    EXPECT_NEAR(pts.joint1.x, 1.0, TOL);
    EXPECT_NEAR(pts.joint1.y, 0.0, TOL);
    EXPECT_NEAR(pts.end_effector.x, 2.0, TOL);
    EXPECT_NEAR(pts.end_effector.y, 0.0, TOL);
}

// Test 2: q1=90°, q2=0 → arm along +y
TEST(ForwardKinematics, Q1_90_Q2_0) {
    auto pts = fk::forward_kinematics(PI / 2.0, 0.0, 1.0, 1.0);
    EXPECT_NEAR(pts.joint1.x, 0.0, TOL);
    EXPECT_NEAR(pts.joint1.y, 1.0, TOL);
    EXPECT_NEAR(pts.end_effector.x, 0.0, TOL);
    EXPECT_NEAR(pts.end_effector.y, 2.0, TOL);
}

// Test 3: q1=0, q2=90° → EE at (L1, L2)
TEST(ForwardKinematics, Q1_0_Q2_90) {
    auto pts = fk::forward_kinematics(0.0, PI / 2.0, 1.0, 1.0);
    EXPECT_NEAR(pts.end_effector.x, 1.0, TOL);
    EXPECT_NEAR(pts.end_effector.y, 1.0, TOL);
}

// Test 4: q1=0, q2=180° → arm folds back, EE at origin (L1==L2)
TEST(ForwardKinematics, Q1_0_Q2_180) {
    auto pts = fk::forward_kinematics(0.0, PI, 1.0, 1.0);
    EXPECT_NEAR(pts.end_effector.x, 0.0, TOL);
    EXPECT_NEAR(pts.end_effector.y, 0.0, TOL);
}

// Test 5: Different link lengths, zero angles
TEST(ForwardKinematics, DifferentLinkLengths) {
    auto pts = fk::forward_kinematics(0.0, 0.0, 2.0, 3.0);
    EXPECT_NEAR(pts.joint1.x, 2.0, TOL);
    EXPECT_NEAR(pts.joint1.y, 0.0, TOL);
    EXPECT_NEAR(pts.end_effector.x, 5.0, TOL);
    EXPECT_NEAR(pts.end_effector.y, 0.0, TOL);
}

// Test 6: Symmetry — q1=45°, q2=−45° → link 2 horizontal
TEST(ForwardKinematics, Symmetry) {
    auto pts = fk::forward_kinematics(PI / 4.0, -PI / 4.0, 1.0, 1.0);
    const double expected_x = std::cos(PI / 4.0) + 1.0;
    const double expected_y = std::sin(PI / 4.0);
    EXPECT_NEAR(pts.end_effector.x, expected_x, TOL);
    EXPECT_NEAR(pts.end_effector.y, expected_y, TOL);
}
