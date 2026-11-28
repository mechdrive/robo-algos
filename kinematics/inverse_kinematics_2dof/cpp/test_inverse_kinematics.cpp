/// @file test_inverse_kinematics.cpp
/// @brief Google Test suite for 2-DOF planar inverse kinematics.

#include "inverse_kinematics.hpp"

#include <cmath>
#include <gtest/gtest.h>

using namespace rfs::kinematics;

static constexpr double L1  = 1.0;
static constexpr double L2  = 0.8;
static constexpr double TOL = 1e-8;
static constexpr double PI  = 3.14159265358979323846;

// ---------------------------------------------------------------- helpers

static void ExpectFK(const JointAngles& ja, double x, double y,
                     double l1 = L1, double l2 = L2) {
    auto [fx, fy] = forward_kinematics(ja.q1, ja.q2, l1, l2);
    EXPECT_NEAR(fx, x, TOL) << "x mismatch";
    EXPECT_NEAR(fy, y, TOL) << "y mismatch";
}

// ---------------------------------------------------- Round-trip IK(FK(q))

class RoundTrip : public ::testing::TestWithParam<std::pair<double, double>> {};

TEST_P(RoundTrip, IK_FK) {
    auto [q1, q2] = GetParam();
    auto [x, y]   = forward_kinematics(q1, q2, L1, L2);
    IKSolution sol = inverse_kinematics(x, y, L1, L2);
    ASSERT_TRUE(sol.reachable);
    ExpectFK(sol.elbow_up,   x, y);
    ExpectFK(sol.elbow_down, x, y);
}

INSTANTIATE_TEST_SUITE_P(Angles, RoundTrip,
    ::testing::Values(
        std::make_pair(0.3,  0.7),
        std::make_pair(-0.5, 1.2),
        std::make_pair(1.0, -0.8),
        std::make_pair(PI / 4, PI / 3),
        std::make_pair(0.0, 0.0)  // fully extended singularity
    ));

// ------------------------------------------------- Both solutions valid

struct TargetXY { double x, y; };

class BothSolutions : public ::testing::TestWithParam<TargetXY> {};

TEST_P(BothSolutions, BothReachTarget) {
    auto [x, y] = GetParam();
    IKSolution sol = inverse_kinematics(x, y, L1, L2);
    ASSERT_TRUE(sol.reachable);
    ExpectFK(sol.elbow_up,   x, y);
    ExpectFK(sol.elbow_down, x, y);
}

INSTANTIATE_TEST_SUITE_P(Targets, BothSolutions,
    ::testing::Values(
        TargetXY{1.0, 0.5},
        TargetXY{0.3, 1.2},
        TargetXY{-0.6, 0.8},
        TargetXY{0.0, 1.0},
        TargetXY{-1.0, -0.5}
    ));

// ------------------------------------------------- Unreachable targets

TEST(Unreachable, TooFar) {
    EXPECT_THROW(inverse_kinematics(3.0, 0.0, L1, L2), std::domain_error);
}

TEST(Unreachable, TooClose) {
    EXPECT_THROW(inverse_kinematics(0.05, 0.0, L1, L2), std::domain_error);
}

TEST(Unreachable, NegativeCoordsTooFar) {
    EXPECT_THROW(inverse_kinematics(-2.0, -2.0, L1, L2), std::domain_error);
}

// ----------------------------------------------------- Boundary / singularity

TEST(Boundary, FullyExtended) {
    double x = L1 + L2;
    double y = 0.0;
    IKSolution sol = inverse_kinematics(x, y, L1, L2);
    ASSERT_TRUE(sol.reachable);
    EXPECT_NEAR(sol.elbow_up.q2, 0.0, 1e-6);
    EXPECT_NEAR(sol.elbow_down.q2, 0.0, 1e-6);
    ExpectFK(sol.elbow_up, x, y);
}

TEST(Boundary, FullyFolded) {
    double r = std::abs(L1 - L2);
    double x = r;
    double y = 0.0;
    IKSolution sol = inverse_kinematics(x, y, L1, L2);
    ASSERT_TRUE(sol.reachable);
    // q2 should be ≈ ±π
    bool ok = std::abs(std::abs(sol.elbow_up.q2)   - PI) < 1e-6 ||
              std::abs(std::abs(sol.elbow_down.q2) - PI) < 1e-6;
    EXPECT_TRUE(ok);
    ExpectFK(sol.elbow_up, x, y);
}

TEST(Boundary, EqualLinksOrigin) {
    double L = 1.0;
    IKSolution sol = inverse_kinematics(0.0, 0.0, L, L);
    ASSERT_TRUE(sol.reachable);
    ExpectFK(sol.elbow_up, 0.0, 0.0, L, L);
}

// ------------------------------------------------- Elbow-up vs elbow-down

class ElbowSigns : public ::testing::TestWithParam<TargetXY> {};

TEST_P(ElbowSigns, UpPositiveDownNegative) {
    auto [x, y] = GetParam();
    IKSolution sol = inverse_kinematics(x, y, L1, L2);
    EXPECT_GE(sol.elbow_up.q2,   -1e-9) << "Elbow-up q2 should be >= 0";
    EXPECT_LE(sol.elbow_down.q2,  1e-9) << "Elbow-down q2 should be <= 0";
}

INSTANTIATE_TEST_SUITE_P(Signs, ElbowSigns,
    ::testing::Values(
        TargetXY{1.0, 0.5},
        TargetXY{0.5, 1.0},
        TargetXY{-0.5, 0.8}
    ));

// ------------------------------------------------- Invalid link lengths

TEST(InvalidInput, NegativeLinkLength) {
    EXPECT_THROW(inverse_kinematics(1.0, 0.0, -1.0, 1.0),
                 std::invalid_argument);
}

TEST(InvalidInput, ZeroLinkLength) {
    EXPECT_THROW(inverse_kinematics(1.0, 0.0, 0.0, 1.0),
                 std::invalid_argument);
}

// ------------------------------------------------- is_reachable helper

TEST(Reachable, InsideWorkspace) {
    EXPECT_TRUE(is_reachable(1.0, 0.5, L1, L2));
}

TEST(Reachable, OutsideWorkspace) {
    EXPECT_FALSE(is_reachable(5.0, 0.0, L1, L2));
}

TEST(Reachable, OnBoundary) {
    EXPECT_TRUE(is_reachable(L1 + L2, 0.0, L1, L2));
    EXPECT_TRUE(is_reachable(std::abs(L1 - L2), 0.0, L1, L2));
}
