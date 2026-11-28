/// @file main.cpp
/// @brief Demo for 2D EKF-SLAM with 6 landmarks.

#include "ekf_slam.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <random>

int main() {
    struct LM { double x, y; };
    constexpr std::array<LM, 6> landmarks{{
        {2.0, 2.5}, {4.0, 4.8}, {0.5, 7.0}, {-3.5, 5.2}, {-4.0, 1.5}, {0.5, -1.2}
    }};

    rfs::slam::EKFSLAM<6> slam;
    std::mt19937 rng(42);
    std::normal_distribution<double> nv(0.0, 0.12), nw(0.0, 0.06), nr(0.0, 0.12), nb(0.0, rfs::deg2rad(2.5));

    Eigen::Vector3d x_true(0.0, 0.0, 0.0);
    for (int k = 0; k < 160; ++k) {
        x_true(0) += 1.2 * std::cos(x_true(2)) * 0.1;
        x_true(1) += 1.2 * std::sin(x_true(2)) * 0.1;
        x_true(2) = rfs::angle_wrap(x_true(2) + 0.4 * 0.1);

        slam.predict(1.2 + nv(rng), 0.4 + nw(rng), 0.1);
        for (int id = 0; id < 6; ++id) {
            const double dx = landmarks[static_cast<size_t>(id)].x - x_true(0);
            const double dy = landmarks[static_cast<size_t>(id)].y - x_true(1);
            if (std::hypot(dx, dy) <= 6.5) {
                slam.update(id, std::hypot(dx, dy) + nr(rng),
                            rfs::angle_wrap(std::atan2(dy, dx) - x_true(2) + nb(rng)));
            }
        }
    }

    const double err = (slam.state().head<2>() - x_true.head<2>()).norm();
    std::printf("EKF-SLAM Demo: final_pose_err=%.4f m\n", err);
    return 0;
}
