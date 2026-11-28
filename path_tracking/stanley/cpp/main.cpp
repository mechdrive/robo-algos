/// @file main.cpp
/// @brief Demo for Stanley controller tracking an S-curve trajectory.

#include "stanley.hpp"

#include <array>
#include <cmath>
#include <cstdio>

int main() {
    using namespace rfs::tracking;
    constexpr int N = 200;
    std::array<StanleyWaypoint, N> path{};
    for (int i = 0; i < N; ++i) {
        const double x = 40.0 * static_cast<double>(i) / (N - 1);
        const double y = 4.0 * std::sin(0.18 * x) + 0.05 * x;
        const double dydx = 4.0 * 0.18 * std::cos(0.18 * x) + 0.05;
        path[static_cast<size_t>(i)] = {x, y, std::atan2(dydx, 1.0)};
    }

    StanleyController ctrl(2.0, 1.6, 0.5);
    double x = 0.0, y = -2.5, theta = 0.2;
    const double v = 4.0, dt = 0.05;
    int min_idx = 0;
    double last_cte = 0.0;

    for (int k = 0; k < 300; ++k) {
        if (std::hypot(path[N - 1].x - x, path[N - 1].y - y) < 1.0) break;
        const double delta = ctrl.compute_steering(x, y, theta, v, path.data(), N, min_idx, &last_cte);
        x += v * std::cos(theta) * dt;
        y += v * std::sin(theta) * dt;
        theta = rfs::angle_wrap(theta + (v / ctrl.wheelbase()) * std::tan(delta) * dt);
    }

    std::printf("Stanley Demo: final pose=(%.3f, %.3f, %.3f), last_cte=%.4f\n", x, y, theta, last_cte);
    return 0;
}
