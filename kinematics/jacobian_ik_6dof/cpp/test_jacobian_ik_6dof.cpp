/// @file test_jacobian_ik_6dof.cpp
/// @brief GoogleTest suite for 6-DOF Jacobian DLS inverse kinematics.

#include "jacobian_ik_6dof.hpp"

#include <gtest/gtest.h>

using namespace rfs::kinematics;

TEST(JacobianIK6DOF, ConvergesToReachablePose) {
    Vec6d q_true;
    q_true << 0.4, 0.6, -0.5, 0.3, 0.7, -0.2;
    const Eigen::Matrix4d T_target = forward_kinematics_dh(default_6dof_table(q_true))[6];

    Vec6d q_init;
    q_init << 0.1, 0.35, -0.25, 0.0, 0.4, 0.0;
    const auto res = jacobian_ik_6dof(T_target, q_init, 0.05, 200, 1e-4);
    EXPECT_TRUE(res.converged);
    EXPECT_LT(res.error_norm, 1e-4);
}

TEST(JacobianIK6DOF, MatchesFiniteDifferenceJacobian) {
    Vec6d q;
    q << 0.3, 0.5, -0.4, 0.2, 0.6, -0.1;
    Eigen::Matrix4d ee;
    const Mat6d J = compute_geometric_jacobian_6dof(q, ee);
    const double eps = 1e-6;
    for (int i = 0; i < 6; ++i) {
        Vec6d qp = q, qm = q;
        qp(i) += eps;
        qm(i) -= eps;
        const Eigen::Vector3d pp = forward_kinematics_dh(default_6dof_table(qp))[6].block<3, 1>(0, 3);
        const Eigen::Vector3d pm = forward_kinematics_dh(default_6dof_table(qm))[6].block<3, 1>(0, 3);
        const Eigen::Vector3d col_fd = (pp - pm) / (2.0 * eps);
        EXPECT_LT((J.block<3, 1>(0, i) - col_fd).norm(), 1e-6);
    }
}

TEST(JacobianIK6DOF, UnreachableTargetStaysFinite) {
    Eigen::Matrix4d T_far = Eigen::Matrix4d::Identity();
    T_far(0, 3) = 5.0;
    const auto res = jacobian_ik_6dof(T_far, Vec6d::Zero(), 0.05, 60);
    EXPECT_FALSE(res.converged);
    EXPECT_TRUE(res.q.allFinite());
}
