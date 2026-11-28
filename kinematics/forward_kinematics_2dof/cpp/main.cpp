/// @file main.cpp
/// @brief Demo: sweep joint angles and print end-effector positions.

#include "forward_kinematics.hpp"

#include <cmath>
#include <cstdio>

int main() {
    constexpr double L1  = 1.0;
    constexpr double L2  = 0.75;
    constexpr int    N   = 20;
    constexpr double PI  = 3.14159265358979323846;

    std::printf("2-DOF Planar Arm — Forward Kinematics Demo\n");
    std::printf("L1 = %.2f, L2 = %.2f\n\n", L1, L2);
    std::printf("%8s  %8s  |  %10s  %10s  |  %10s  %10s\n",
                "q1(deg)", "q2(deg)", "joint1.x", "joint1.y",
                "EE.x", "EE.y");
    std::printf("%s\n", std::string(72, '-').c_str());

    for (int i = 0; i <= N; ++i) {
        const double t  = static_cast<double>(i) / N;
        const double q1 = 2.0 * PI * t;
        const double q2 = 4.0 * PI * t;

        auto pts = rfs::kinematics::forward_kinematics(q1, q2, L1, L2);

        std::printf("%8.1f  %8.1f  |  %+10.4f  %+10.4f  |  %+10.4f  %+10.4f\n",
                    q1 * 180.0 / PI, q2 * 180.0 / PI,
                    pts.joint1.x, pts.joint1.y,
                    pts.end_effector.x, pts.end_effector.y);
    }

    return 0;
}
