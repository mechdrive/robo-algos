/// @file test_particle_filter.cpp
/// @brief GoogleTest suite for Particle Filter localization.

#include "particle_filter.hpp"

#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <random>

using namespace rfs::localization;

TEST(ParticleFilter, GlobalConvergence) {
    constexpr std::array<PFLandmark, 4> landmarks{{{0.0, 4.0}, {8.0, 4.0}, {8.0, -4.0}, {0.0, -4.0}}};
    std::mt19937 rng(142);
    std::normal_distribution<double> nv(0.0, 0.1), nw(0.0, 0.05), nr(0.0, 0.2);

    ParticleFilter<300> pf(42);
    pf.init_uniform(-2.0, 10.0, -6.0, 6.0);

    rfs::Pose2D truth{0.0, 0.0, 0.0};
    for (int k = 0; k < 80; ++k) {
        truth.x += 1.2 * std::cos(truth.theta) * 0.1;
        truth.y += 1.2 * std::sin(truth.theta) * 0.1;
        truth.theta = rfs::angle_wrap(truth.theta + 0.35 * 0.1);
        pf.predict(1.2 + nv(rng), 0.35 + nw(rng), 0.1);
        std::array<double, 4> ranges{};
        for (size_t j = 0; j < 4; ++j) {
            ranges[j] = std::hypot(landmarks[j].x - truth.x, landmarks[j].y - truth.y) + nr(rng);
        }
        pf.update(ranges.data(), landmarks.data(), 4);
    }
    const auto est = pf.estimate();
    EXPECT_LT(std::hypot(est.x - truth.x, est.y - truth.y), 0.7);
}

TEST(ParticleFilter, WeightsNormalized) {
    ParticleFilter<100> pf(42);
    pf.init_gaussian(0.0, 0.0, 0.0, 1.0, 1.0, 0.3);
    constexpr std::array<PFLandmark, 2> lms{{{0.0, 4.0}, {8.0, 4.0}}};
    constexpr std::array<double, 2> ranges{4.0, 8.94};
    pf.update(ranges.data(), lms.data(), 2);

    double sum = 0.0;
    for (const auto& p : pf.particles()) {
        EXPECT_GE(p.weight, 0.0);
        sum += p.weight;
    }
    EXPECT_NEAR(sum, 1.0, 1e-9);
}

TEST(ParticleFilter, RecoversFromOffsetGuess) {
    constexpr std::array<PFLandmark, 4> landmarks{{{0.0, 4.0}, {8.0, 4.0}, {8.0, -4.0}, {0.0, -4.0}}};
    ParticleFilter<250> pf(7);
    pf.init_gaussian(4.0, 2.0, 0.5, 2.5, 2.5, 0.8);
    constexpr std::array<double, 4> ranges{4.0, 8.944, 8.944, 4.0};
    for (int k = 0; k < 20; ++k) {
        pf.predict(0.0, 0.0, 0.1, 0.08, 0.03);
        pf.update(ranges.data(), landmarks.data(), 4);
    }
    const auto est = pf.estimate();
    EXPECT_LT(std::hypot(est.x, est.y), 0.7);
}
