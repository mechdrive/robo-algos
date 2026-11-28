/// @file main.cpp
/// @brief Demo program that prints 2D transforms to the console.

#include "transforms_2d.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>

int main() {
    using namespace rfs::kinematics;
    constexpr double PI = 3.14159265358979323846;

    std::cout << std::fixed << std::setprecision(6);
    std::cout << "=== 2D Transforms Demo (C++) ===\n\n";

    // --- 1. Rotation matrix for 45° ---
    const double theta = PI / 4.0;
    Eigen::Matrix2d R = rotation_matrix_2d(theta);
    std::cout << "R(45°):\n" << R << "\n\n";

    // --- 2. Homogeneous transform: rotate 45°, translate (1, 2) ---
    Eigen::Matrix3d T = homogeneous_transform_2d(theta, 1.0, 2.0);
    std::cout << "T (θ=45°, tx=1, ty=2):\n" << T << "\n\n";

    // --- 3. Inverse ---
    Eigen::Matrix3d T_inv = inverse_transform_2d(T);
    std::cout << "T⁻¹:\n" << T_inv << "\n\n";

    // --- 4. Verify T · T⁻¹ = I ---
    Eigen::Matrix3d I_check = compose_transforms(T, T_inv);
    std::cout << "T · T⁻¹ (should be I):\n" << I_check << "\n\n";

    // --- 5. Transform a point ---
    Eigen::Vector2d p(1.0, 0.0);
    Eigen::Vector2d p_out = transform_point(T, p);
    std::cout << "Point (" << p.transpose() << ") → ("
              << p_out.transpose() << ")\n\n";

    // --- 6. Composition ---
    Eigen::Matrix3d T_01 = homogeneous_transform_2d(PI / 4, 1.0, 0.0);
    Eigen::Matrix3d T_12 = homogeneous_transform_2d(PI / 4, 0.0, 1.0);
    Eigen::Matrix3d T_02 = compose_transforms(T_01, T_12);
    std::cout << "T_01:\n" << T_01 << "\n\n";
    std::cout << "T_12:\n" << T_12 << "\n\n";
    std::cout << "T_02 = T_01 · T_12:\n" << T_02 << "\n";

    return 0;
}
