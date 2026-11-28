#pragma once
/// @file inverse_kinematics.hpp
/// @brief Analytical inverse kinematics for a 2-DOF planar arm.

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace rfs {
namespace kinematics {

/// A pair of joint angles (q1, q2) in radians.
struct JointAngles {
    double q1{0.0};
    double q2{0.0};
};

/// Result of an IK query — contains both elbow-up and elbow-down solutions
/// and a reachability flag.
struct IKSolution {
    JointAngles elbow_up;
    JointAngles elbow_down;
    bool reachable{false};
};

/// Forward kinematics helper — returns (x, y).
inline std::pair<double, double>
forward_kinematics(double q1, double q2, double L1 = 1.0, double L2 = 1.0) {
    double x = L1 * std::cos(q1) + L2 * std::cos(q1 + q2);
    double y = L1 * std::sin(q1) + L2 * std::sin(q1 + q2);
    return {x, y};
}

/// Check whether (x, y) is within the reachable workspace.
inline bool
is_reachable(double x, double y, double L1 = 1.0, double L2 = 1.0) {
    double r = std::hypot(x, y);
    constexpr double eps = 1e-9;
    return r >= std::abs(L1 - L2) - eps && r <= L1 + L2 + eps;
}

/// Compute analytical IK for a 2-DOF planar arm.
///
/// @param x  Target x coordinate.
/// @param y  Target y coordinate.
/// @param L1 Length of link 1 (must be > 0).
/// @param L2 Length of link 2 (must be > 0).
/// @return   IKSolution with both configurations and a reachable flag.
/// @throws   std::invalid_argument if link lengths are non-positive.
/// @throws   std::domain_error     if the target is unreachable.
IKSolution inverse_kinematics(double x, double y,
                              double L1 = 1.0, double L2 = 1.0);

} // namespace kinematics
} // namespace rfs
