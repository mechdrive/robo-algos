/// @file forward_kinematics.cpp
/// @brief Implementation of the 2-DOF planar FK.

#include "forward_kinematics.hpp"

#include <cmath>

namespace rfs::kinematics {

ArmPoints forward_kinematics(double q1, double q2, double L1, double L2) {
    ArmPoints pts;

    pts.base = {0.0, 0.0};

    pts.joint1.x = L1 * std::cos(q1);
    pts.joint1.y = L1 * std::sin(q1);

    const double q12 = q1 + q2;
    pts.end_effector.x = pts.joint1.x + L2 * std::cos(q12);
    pts.end_effector.y = pts.joint1.y + L2 * std::sin(q12);

    return pts;
}

}  // namespace rfs::kinematics
