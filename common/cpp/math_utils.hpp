#pragma once

#include <cmath>
#include <Eigen/Dense>

namespace rfs {

constexpr double PI = 3.14159265358979323846;

inline double angle_wrap(double angle) {
    angle = std::fmod(angle + PI, 2.0 * PI);
    if (angle < 0.0) {
        angle += 2.0 * PI;
    }
    return angle - PI;
}

inline double deg2rad(double deg) {
    return deg * (PI / 180.0);
}

inline double rad2deg(double rad) {
    return rad * (180.0 / PI);
}

inline Eigen::Matrix2d rotation_matrix_2d(double theta) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    Eigen::Matrix2d rot;
    rot << c, -s,
           s,  c;
    return rot;
}

inline Eigen::Matrix3d homogeneous_transform_2d(double x, double y, double theta) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    Eigen::Matrix3d tf;
    tf << c, -s, x,
          s,  c, y,
          0.0, 0.0, 1.0;
    return tf;
}

}  // namespace rfs
