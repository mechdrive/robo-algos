/// @file main.cpp
/// @brief Demo for 1D Kalman Filter tracking with fixed seed.

#include "kalman_filter_1d.hpp"

#include <cmath>
#include <cstdio>
#include <random>

int main() {
    std::mt19937 rng(42);
    std::normal_distribution<double> proc_noise(0.0, 0.05);
    std::normal_distribution<double> meas_noise(0.0, 0.8);

    rfs::localization::KalmanFilter1D kf(-4.0, 10.0, 0.0025, 0.64);
    double x_true = 0.0;
    double sq_meas = 0.0;
    double sq_est = 0.0;
    constexpr int N = 80;

    for (int k = 0; k < N; ++k) {
        const double u = 0.1;
        x_true += u + proc_noise(rng);
        const double z = x_true + meas_noise(rng);
        kf.predict(u);
        const double x_hat = kf.update(z);
        sq_meas += (z - x_true) * (z - x_true);
        sq_est += (x_hat - x_true) * (x_hat - x_true);
    }

    std::printf("1D KF Demo: meas_RMSE=%.4f, kf_RMSE=%.4f\n",
                std::sqrt(sq_meas / N), std::sqrt(sq_est / N));
    return 0;
}
