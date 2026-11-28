/// @file main.cpp
/// @brief Demo for Particle Filter global localization.

#include "particle_filter.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <random>

int main() {
    using namespace rfs::localization;
    constexpr std::array<PFLandmark, 4> landmarks{{{0.0, 4.0}, {8.0, 4.0}, {8.0, -4.0}, {0.0, -4.0}}};
    std::mt19937 rng(142);
    std::normal_distribution<double> nv(0.0, 0.1), nw(0.0, 0.05), nr(0.0, 0.2);

    ParticleFilter<300> pf(42);
    pf.init_uniform(-2.0, 10.0, -6.0, 6.0);

    rfs::Pose2D truth{0.0, 0.0, 0.0};
    constexpr double dt = 0.1;
    for (int k = 0; k < 80; ++k) {
        truth.x += 1.2 * std::cos(truth.theta) * dt;
        truth.y += 1.2 * std::sin(truth.theta) * dt;
        truth.theta = rfs::angle_wrap(truth.theta + 0.35 * dt);

        pf.predict(1.2 + nv(rng), 0.35 + nw(rng), dt);
        std::array<double, 4> ranges{};
        for (size_t j = 0; j < 4; ++j) {
            ranges[j] = std::hypot(landmarks[j].x - truth.x, landmarks[j].y - truth.y) + nr(rng);
        }
        pf.update(ranges.data(), landmarks.data(), 4);
    }

    const auto est = pf.estimate();
    const double err = std::hypot(est.x - truth.x, est.y - truth.y);
    std::printf("Particle Filter Demo: final_pos_err=%.4f m\n", err);
    return 0;
}
