/// @file main.cpp
/// @brief Demo for EKF landmark localization.

#include "extended_kalman_filter.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <random>

int main() {
    using namespace rfs::localization;
    constexpr std::array<Landmark2D, 4> landmarks{{{0.0, 4.0}, {8.0, 4.0}, {8.0, -4.0}, {0.0, -4.0}}};

    std::mt19937 rng(42);
    std::normal_distribution<double> n_v(0.0, 0.12);
    std::normal_distribution<double> n_w(0.0, 0.06);
    std::normal_distribution<double> n_r(0.0, 0.15);
    std::normal_distribution<double> n_b(0.0, rfs::deg2rad(3.0));

    Eigen::Vector3d x_true(0.0, 0.0, 0.0);
    ExtendedKalmanFilter ekf;
    ekf.set_state(Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Matrix3d::Identity() * 2.0);

    double err_sum = 0.0;
    constexpr int N = 120;
    constexpr double dt = 0.1;
    for (int k = 0; k < N; ++k) {
        x_true(0) += 1.2 * std::cos(x_true(2)) * dt;
        x_true(1) += 1.2 * std::sin(x_true(2)) * dt;
        x_true(2) = rfs::angle_wrap(x_true(2) + 0.35 * dt);

        ekf.predict(1.2 + n_v(rng), 0.35 + n_w(rng), dt);
        for (const auto& lm : landmarks) {
            const double dx = lm.x - x_true(0);
            const double dy = lm.y - x_true(1);
            const double r_m = std::hypot(dx, dy) + n_r(rng);
            const double b_m = rfs::angle_wrap(std::atan2(dy, dx) - x_true(2) + n_b(rng));
            ekf.update_landmark(r_m, b_m, lm);
        }
        err_sum += (ekf.state().head<2>() - x_true.head<2>()).norm();
    }

    std::printf("EKF Demo: mean_pos_err=%.4f m\n", err_sum / N);
    return 0;
}
