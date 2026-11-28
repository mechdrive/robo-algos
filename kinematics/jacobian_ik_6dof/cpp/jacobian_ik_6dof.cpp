/// @file jacobian_ik_6dof.cpp
/// @brief Implementation of 6-DOF Damped Least Squares Jacobian IK.

#include "jacobian_ik_6dof.hpp"

namespace rfs::kinematics {

std::array<DHParam, 6> default_6dof_table(const Vec6d& q) {
    return {{
        {0.0,  rfs::PI / 2.0, 0.40, q(0)},
        {0.45, 0.0,           0.0,  q(1)},
        {0.05, rfs::PI / 2.0, 0.0,  q(2)},
        {0.0, -rfs::PI / 2.0, 0.40, q(3)},
        {0.0,  rfs::PI / 2.0, 0.0,  q(4)},
        {0.0,  0.0,           0.12, q(5)},
    }};
}

Mat6d compute_geometric_jacobian_6dof(const Vec6d& q, Eigen::Matrix4d& out_ee) {
    const auto frames = forward_kinematics_dh(default_6dof_table(q));
    out_ee = frames[6];
    const Eigen::Vector3d p_e = out_ee.block<3, 1>(0, 3);

    Mat6d J = Mat6d::Zero();
    for (size_t i = 0; i < 6; ++i) {
        const Eigen::Vector3d z_prev = frames[i].block<3, 1>(0, 2);
        const Eigen::Vector3d p_prev = frames[i].block<3, 1>(0, 3);
        J.block<3, 1>(0, static_cast<Eigen::Index>(i)) = z_prev.cross(p_e - p_prev);
        J.block<3, 1>(3, static_cast<Eigen::Index>(i)) = z_prev;
    }
    return J;
}

Vec6d compute_pose_error(const Eigen::Matrix4d& T_current, const Eigen::Matrix4d& T_target) {
    Vec6d err;
    err.head<3>() = T_target.block<3, 1>(0, 3) - T_current.block<3, 1>(0, 3);
    const Eigen::Matrix3d Rc = T_current.block<3, 3>(0, 0);
    const Eigen::Matrix3d Rd = T_target.block<3, 3>(0, 0);
    err.tail<3>() = 0.5 * (Rc.col(0).cross(Rd.col(0)) +
                           Rc.col(1).cross(Rd.col(1)) +
                           Rc.col(2).cross(Rd.col(2)));
    return err;
}

IK6Result jacobian_ik_6dof(const Eigen::Matrix4d& T_target,
                           const Vec6d& q_init,
                           double damping,
                           int max_iter,
                           double tol,
                           double step_scale) {
    IK6Result res;
    res.q = q_init;
    const Mat6d lam2_I = (damping * damping) * Mat6d::Identity();

    for (int it = 1; it <= max_iter; ++it) {
        Eigen::Matrix4d T_ee;
        const Mat6d J = compute_geometric_jacobian_6dof(res.q, T_ee);
        const Vec6d err = compute_pose_error(T_ee, T_target);
        res.error_norm = err.norm();
        res.iterations = it;
        if (res.error_norm < tol) {
            res.converged = true;
            return res;
        }
        const Vec6d dq = J.transpose() * (J * J.transpose() + lam2_I).ldlt().solve(err);
        res.q += step_scale * dq;
        for (int i = 0; i < 6; ++i) {
            res.q(i) = rfs::angle_wrap(res.q(i));
        }
    }
    return res;
}

}  // namespace rfs::kinematics
