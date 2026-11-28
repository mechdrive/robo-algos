/// @file main.cpp
/// @brief Demo for 6-DOF Damped Least Squares Jacobian IK.

#include "jacobian_ik_6dof.hpp"

#include <cstdio>

int main() {
    using namespace rfs::kinematics;
    Vec6d q_true;
    q_true << 0.4, 0.6, -0.5, 0.3, 0.7, -0.2;
    const Eigen::Matrix4d T_target = forward_kinematics_dh(default_6dof_table(q_true))[6];

    Vec6d q_init;
    q_init << 0.1, 0.35, -0.25, 0.0, 0.4, 0.0;
    const auto res = jacobian_ik_6dof(T_target, q_init);
    std::printf("6-DOF Jacobian IK: converged=%s, iters=%d, err=%.6e\n",
                res.converged ? "true" : "false", res.iterations, res.error_norm);
    return res.converged ? 0 : 1;
}
