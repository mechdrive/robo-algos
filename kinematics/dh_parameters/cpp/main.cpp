/// @file main.cpp
/// @brief Demo printing 6-DOF end-effector pose via standard DH parameters.

#include "dh_parameters.hpp"

#include <array>
#include <iostream>

int main() {
    constexpr double PI = 3.14159265358979323846;
    const std::array<rfs::kinematics::DHParam, 6> arm{{
        {0.0, PI / 2.0, 0.40, 0.3},
        {0.45, 0.0, 0.0, 0.5},
        {0.05, PI / 2.0, 0.0, -0.4},
        {0.0, -PI / 2.0, 0.40, 0.2},
        {0.0, PI / 2.0, 0.0, 0.5},
        {0.0, 0.0, 0.12, 0.1},
    }};
    const auto frames = rfs::kinematics::forward_kinematics_dh(arm);
    std::cout << "6-DOF DH End-Effector Pose:\n" << frames[6] << "\n";
    return 0;
}
