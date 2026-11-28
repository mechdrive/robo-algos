#pragma once
/// @file transforms_2d.hpp
/// @brief 2D rigid-body transforms using Eigen.
///
/// Namespace: rfs::kinematics

#ifndef RFS_KINEMATICS_TRANSFORMS_2D_HPP
#define RFS_KINEMATICS_TRANSFORMS_2D_HPP

#include <Eigen/Dense>

namespace rfs {
namespace kinematics {

/// Return the 2×2 rotation matrix for angle @p theta (radians).
///
/// R(θ) = [[cos θ, −sin θ],
///          [sin θ,  cos θ]]
Eigen::Matrix2d rotation_matrix_2d(double theta);

/// Return the 3×3 homogeneous transform for rotation @p theta and
/// translation (@p tx, @p ty).
///
/// T = [[cos θ, −sin θ, tx],
///      [sin θ,  cos θ, ty],
///      [  0  ,    0  ,  1]]
Eigen::Matrix3d homogeneous_transform_2d(double theta, double tx, double ty);

/// Efficiently invert a 3×3 homogeneous transform.
///
/// T⁻¹ = [[Rᵀ, −Rᵀ t],
///         [0 0,    1 ]]
Eigen::Matrix3d inverse_transform_2d(const Eigen::Matrix3d& T);

/// Compose two transforms: T_result = T1 · T2.
Eigen::Matrix3d compose_transforms(const Eigen::Matrix3d& T1,
                                   const Eigen::Matrix3d& T2);

/// Apply a 3×3 homogeneous transform to a 2D point and return the
/// transformed 2D point.
Eigen::Vector2d transform_point(const Eigen::Matrix3d& T,
                                const Eigen::Vector2d& point);

}  // namespace kinematics
}  // namespace rfs

#endif  // RFS_KINEMATICS_TRANSFORMS_2D_HPP
