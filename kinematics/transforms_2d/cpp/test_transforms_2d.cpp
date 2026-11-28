/// @file test_transforms_2d.cpp
/// @brief GoogleTest suite for 2D transforms, mirroring the Python tests.

#include "transforms_2d.hpp"

#include <cmath>
#include <gtest/gtest.h>

using namespace rfs::kinematics;

static constexpr double TOL = 1e-10;
static constexpr double PI = 3.14159265358979323846;

// Helper: compare two Eigen matrices element-wise with EXPECT_NEAR.
template <typename Derived>
void ExpectMatrixNear(const Eigen::MatrixBase<Derived>& A,
                      const Eigen::MatrixBase<Derived>& B,
                      double tol = TOL) {
    ASSERT_EQ(A.rows(), B.rows());
    ASSERT_EQ(A.cols(), B.cols());
    for (int r = 0; r < A.rows(); ++r)
        for (int c = 0; c < A.cols(); ++c)
            EXPECT_NEAR(A(r, c), B(r, c), tol)
                << "Mismatch at (" << r << ", " << c << ")";
}

// ---- Test 1: Identity rotation (θ = 0) ------------------------------------

TEST(Rotation, Identity) {
    Eigen::Matrix2d R = rotation_matrix_2d(0.0);
    ExpectMatrixNear(R, Eigen::Matrix2d::Identity());
}

// ---- Test 2: 90-degree rotation -------------------------------------------

TEST(Rotation, Ninety_Degrees) {
    Eigen::Matrix2d R = rotation_matrix_2d(PI / 2.0);
    Eigen::Vector2d result = R * Eigen::Vector2d(1.0, 0.0);
    EXPECT_NEAR(result(0), 0.0, TOL);
    EXPECT_NEAR(result(1), 1.0, TOL);
}

// ---- Test 3: Orthogonality ------------------------------------------------

class OrthogonalityTest : public ::testing::TestWithParam<double> {};

TEST_P(OrthogonalityTest, RtR_Is_Identity_And_Det_Is_One) {
    double theta = GetParam();
    Eigen::Matrix2d R = rotation_matrix_2d(theta);

    // R^T R = I
    ExpectMatrixNear(R.transpose() * R, Eigen::Matrix2d::Identity());

    // det(R) = 1
    EXPECT_NEAR(R.determinant(), 1.0, TOL);
}

INSTANTIATE_TEST_SUITE_P(
    Angles, OrthogonalityTest,
    ::testing::Values(0.0, PI / 6.0, PI / 4.0, PI / 3.0,
                      PI / 2.0, PI, 3.0 * PI / 2.0, 5.5));

// ---- Test 4: Inverse transform round-trip ---------------------------------

struct InverseParams {
    double theta, tx, ty;
};

class InverseTest : public ::testing::TestWithParam<InverseParams> {};

TEST_P(InverseTest, T_Times_Tinv_Is_Identity) {
    auto [theta, tx, ty] = GetParam();
    Eigen::Matrix3d T     = homogeneous_transform_2d(theta, tx, ty);
    Eigen::Matrix3d T_inv = inverse_transform_2d(T);
    Eigen::Matrix3d product = compose_transforms(T, T_inv);
    ExpectMatrixNear(product, Eigen::Matrix3d::Identity());
}

INSTANTIATE_TEST_SUITE_P(
    Cases, InverseTest,
    ::testing::Values(InverseParams{0.0,       0.0,  0.0},
                      InverseParams{PI / 4,    1.0,  2.0},
                      InverseParams{PI / 2,   -3.0,  4.5},
                      InverseParams{1.234,     5.6, -7.8}));

// ---- Test 5: Composition --------------------------------------------------

TEST(Composition, Sequential_Equals_Composed) {
    Eigen::Matrix3d T_01 = homogeneous_transform_2d(PI / 4, 1.0, 0.0);
    Eigen::Matrix3d T_12 = homogeneous_transform_2d(PI / 4, 0.0, 1.0);
    Eigen::Matrix3d T_02 = compose_transforms(T_01, T_12);

    Eigen::Vector2d p(1.0, 1.0);

    // Via composed transform
    Eigen::Vector2d p_compose = transform_point(T_02, p);

    // Via sequential application
    Eigen::Vector2d p_seq = transform_point(T_01, transform_point(T_12, p));

    EXPECT_NEAR(p_compose(0), p_seq(0), TOL);
    EXPECT_NEAR(p_compose(1), p_seq(1), TOL);
}

// ---- Test 6: Distance preservation ----------------------------------------

TEST(RigidBody, DistancePreservation) {
    Eigen::Matrix3d T = homogeneous_transform_2d(PI / 3.0, 2.0, -1.0);
    Eigen::Vector2d p1(1.0, 2.0), p2(4.0, 6.0);

    double dist_before = (p2 - p1).norm();
    double dist_after  = (transform_point(T, p2) - transform_point(T, p1)).norm();

    EXPECT_NEAR(dist_before, dist_after, TOL);
}

// ---- Test 7: Rotation addition --------------------------------------------

TEST(Rotation, AngleAddition) {
    double a = PI / 5.0, b = PI / 7.0;
    Eigen::Matrix2d R_ab  = rotation_matrix_2d(a) * rotation_matrix_2d(b);
    Eigen::Matrix2d R_sum = rotation_matrix_2d(a + b);
    ExpectMatrixNear(R_ab, R_sum);
}
