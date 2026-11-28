/// @file transforms_2d.cpp
/// @brief Implementation of 2D rigid-body transforms.

#include "transforms_2d.hpp"
#include <cmath>

namespace rfs {
namespace kinematics {

// -----------------------------------------------------------------------
// 2×2 rotation matrix
// -----------------------------------------------------------------------
Eigen::Matrix2d rotation_matrix_2d(double theta) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    Eigen::Matrix2d R;
    R << c, -s,
         s,  c;
    return R;
}

// -----------------------------------------------------------------------
// 3×3 homogeneous transform
// -----------------------------------------------------------------------
Eigen::Matrix3d homogeneous_transform_2d(double theta, double tx, double ty) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    Eigen::Matrix3d T;
    T << c, -s, tx,
         s,  c, ty,
         0,  0,  1;
    return T;
}

// -----------------------------------------------------------------------
// Efficient inverse using R^T
// -----------------------------------------------------------------------
Eigen::Matrix3d inverse_transform_2d(const Eigen::Matrix3d& T) {
    // Extract the rotation block and translation vector.
    Eigen::Matrix2d R  = T.block<2, 2>(0, 0);
    Eigen::Vector2d t  = T.block<2, 1>(0, 2);
    Eigen::Matrix2d Rt = R.transpose();

    Eigen::Matrix3d T_inv = Eigen::Matrix3d::Identity();
    T_inv.block<2, 2>(0, 0) = Rt;
    T_inv.block<2, 1>(0, 2) = -Rt * t;
    return T_inv;
}

// -----------------------------------------------------------------------
// Composition
// -----------------------------------------------------------------------
Eigen::Matrix3d compose_transforms(const Eigen::Matrix3d& T1,
                                   const Eigen::Matrix3d& T2) {
    return T1 * T2;
}

// -----------------------------------------------------------------------
// Apply transform to a 2D point
// -----------------------------------------------------------------------
Eigen::Vector2d transform_point(const Eigen::Matrix3d& T,
                                const Eigen::Vector2d& point) {
    Eigen::Vector3d p_hom;
    p_hom << point(0), point(1), 1.0;
    Eigen::Vector3d result = T * p_hom;
    return result.head<2>();
}

}  // namespace kinematics
}  // namespace rfs
