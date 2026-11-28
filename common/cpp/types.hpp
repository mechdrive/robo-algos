#pragma once

#include <Eigen/Dense>
#include <array>

namespace rfs {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat2 = Eigen::Matrix2d;
using Mat3 = Eigen::Matrix3d;

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

struct JointAngles2DOF {
    double q1 = 0.0;
    double q2 = 0.0;
};

}  // namespace rfs
