/// @file main.cpp
/// @brief Demo for Pure Pursuit tracking an S-curve path.

#include "pure_pursuit.hpp"

#include <array>
#include <cmath>
#include <cstdio>

int main() {
    using namespace rfs::tracking;
    constexpr int N = 200;
    std::array<Waypoint2D, N> path{};
    for (int i = 0; i < N; ++i) {
        const double x = 40.0 * static_cast<double>(i) / (N - 1);
        path[static_cast<size_t>(i)] = {x, 4.0 * std::sin(0.18 * x) + 0.05 * x};
    }

    PurePursuitController ctrl(2.0, 1.8, 0.35);
    double x = 0.0, y = -2.5, theta = 0.2;
    const double v = 4.0, dt = 0.05;
    int min_idx = 0;

    for (int k = 0; k < 300; ++k) {
        if (std::hypot(path[N - 1].x - x, path[N - 1].y - y) < 1.0) break;
        const double delta = ctrl.compute_steering(x, y, theta, v, path.data(), N, min_idx);
        x += v * std::cos(theta) * dt;
        y += v * std::sin(theta) * dt;
        theta = rfs::angle_wrap(theta + (v / ctrl.wheelbase()) * std::tan(delta) * dt);
    }

    std::printf("Pure Pursuit Demo: final pose=(%.3f, %.3f, %.3f)\n", x, y, theta);
    return 0;
}
