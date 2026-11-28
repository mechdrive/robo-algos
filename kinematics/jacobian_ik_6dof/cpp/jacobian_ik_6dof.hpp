#pragma once
/// @file jacobian_ik_6dof.hpp
/// @brief Fixed-size Eigen 6-DOF geometric Jacobian and Damped Least Squares IK.

#include "dh_parameters.hpp"
#include "math_utils.hpp"

#include <Eigen/Dense>
#include <array>

namespace rfs::kinematics {

using Vec6d = Eigen::Matrix<double, 6, 1>;
using Mat6d = Eigen::Matrix<double, 6, 6>;

struct IK6Result {
    Vec6d q = Vec6d::Zero();
    bool converged = false;
    int iterations = 0;
    double error_norm = 0.0;
};

std::array<DHParam, 6> default_6dof_table(const Vec6d& q);
Mat6d compute_geometric_jacobian_6dof(const Vec6d& q, Eigen::Matrix4d& out_ee);
Vec6d compute_pose_error(const Eigen::Matrix4d& T_current, const Eigen::Matrix4d& T_target);

IK6Result jacobian_ik_6dof(const Eigen::Matrix4d& T_target,
                           const Vec6d& q_init,
                           double damping = 0.05,
                           int max_iter = 200,
                           double tol = 1e-4,
                           double step_scale = 0.8);

}  // namespace rfs::kinematics
