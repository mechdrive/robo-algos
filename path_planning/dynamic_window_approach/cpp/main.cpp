/// @file main.cpp
/// @brief Demo for Dynamic Window Approach obstacle avoidance.

#include "dynamic_window_approach.hpp"

#include <array>
#include <cmath>
#include <cstdio>

int main() {
    using namespace rfs::planning;
    constexpr std::array<DWAObstacle, 6> obstacles{{
        {2.2, 2.0}, {3.5, 4.5}, {5.0, 3.8}, {5.8, 6.2}, {7.5, 6.8}, {7.2, 8.6}
    }};
    const DWAConfig cfg;
    DWAState state{0.0, 0.0, rfs::PI / 4.0, 0.0, 0.0};
    const double gx = 10.0, gy = 10.0;
    int steps = 0;

    for (int k = 0; k < 260; ++k) {
        if (std::hypot(gx - state.x, gy - state.y) <= cfg.robot_radius) break;
        const auto cmd = dwa_control(state, gx, gy, obstacles.data(), static_cast<int>(obstacles.size()), cfg);
        state = dwa_motion_step(state, cmd.v, cmd.omega, cfg.dt);
        ++steps;
    }

    std::printf("DWA Demo: steps=%d, final=(%.3f, %.3f), goal_dist=%.3f m\n",
                steps, state.x, state.y, std::hypot(gx - state.x, gy - state.y));
    return 0;
}
