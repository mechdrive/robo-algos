/// @file main.cpp
/// @brief Demo for 2D constant-velocity Kalman Filter.

#include "kalman_filter_2d.hpp"

#include <cmath>
#include <cstdio>
#include <random>

int main() {
    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 0.65);

    rfs::localization::KalmanFilter2D kf(0.1, 0.8, 0.65 * 0.65);
    double sum_raw = 0.0;
    double sum_est = 0.0;
    constexpr int N = 80;

    for (int k = 0; k < N; ++k) {
        const double t = k * 0.1;
        const double tx = 1.5 * t;
        const double ty = 2.0 * std::sin(0.5 * t);
        const Eigen::Vector2d z(tx + noise(rng), ty + noise(rng));
        kf.predict();
        const auto est = kf.update(z);
        sum_raw += std::hypot(z(0) - tx, z(1) - ty);
        sum_est += std::hypot(est(0) - tx, est(1) - ty);
    }

    std::printf("2D KF Demo: raw_err=%.4f m, kf_err=%.4f m\n", sum_raw / N, sum_est / N);
    return 0;
}
