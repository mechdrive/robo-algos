#pragma once
/// @file forward_kinematics.hpp
/// @brief Forward kinematics for a 2-DOF planar robot arm.

namespace rfs::kinematics {

/// Simple 2-D vector.
struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

/// Positions of the three key points on the arm.
struct ArmPoints {
    Vec2 base;          ///< Always (0, 0).
    Vec2 joint1;        ///< End of link 1.
    Vec2 end_effector;  ///< Tip of link 2.
};

/// Compute the forward kinematics of a 2-DOF planar arm.
///
/// @param q1  Joint-1 angle in radians (from the x-axis).
/// @param q2  Joint-2 angle in radians (from link 1).
/// @param L1  Length of link 1 (default 1.0).
/// @param L2  Length of link 2 (default 1.0).
/// @return    ArmPoints containing base, joint1 and end-effector positions.
ArmPoints forward_kinematics(double q1, double q2,
                             double L1 = 1.0, double L2 = 1.0);

}  // namespace rfs::kinematics
