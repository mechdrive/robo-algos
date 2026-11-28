#pragma once
/// @file particle_filter.hpp
/// @brief Fixed-capacity embedded-friendly Particle Filter with systematic resampling.

#include "math_utils.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <random>

namespace rfs::localization {

struct Particle {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double weight = 1.0;
};

struct PFLandmark {
    double x = 0.0;
    double y = 0.0;
};

template <int N>
class ParticleFilter {
public:
    explicit ParticleFilter(unsigned int seed = 42) : rng_(seed) {
        for (auto& p : particles_) {
            p.weight = 1.0 / static_cast<double>(N);
        }
    }

    void init_uniform(double xmin, double xmax, double ymin, double ymax) {
        std::uniform_real_distribution<double> ux(xmin, xmax);
        std::uniform_real_distribution<double> uy(ymin, ymax);
        std::uniform_real_distribution<double> ut(-rfs::PI, rfs::PI);
        for (auto& p : particles_) {
            p.x = ux(rng_);
            p.y = uy(rng_);
            p.theta = ut(rng_);
            p.weight = 1.0 / static_cast<double>(N);
        }
    }

    void init_gaussian(double x0, double y0, double theta0, double sx, double sy, double st) {
        std::normal_distribution<double> nx(x0, sx);
        std::normal_distribution<double> ny(y0, sy);
        std::normal_distribution<double> nt(theta0, st);
        for (auto& p : particles_) {
            p.x = nx(rng_);
            p.y = ny(rng_);
            p.theta = rfs::angle_wrap(nt(rng_));
            p.weight = 1.0 / static_cast<double>(N);
        }
    }

    void predict(double v, double omega, double dt, double v_std = 0.15, double omega_std = 0.08) {
        std::normal_distribution<double> nv(v, v_std);
        std::normal_distribution<double> nw(omega, omega_std);
        for (auto& p : particles_) {
            const double vn = nv(rng_);
            const double wn = nw(rng_);
            p.x += vn * std::cos(p.theta) * dt;
            p.y += vn * std::sin(p.theta) * dt;
            p.theta = rfs::angle_wrap(p.theta + wn * dt);
        }
    }

    void update(const double* ranges, const PFLandmark* landmarks, int num_lm, double range_std = 0.35) {
        const double inv_2var = 1.0 / (2.0 * range_std * range_std);
        std::array<double, N> log_w{};
        double max_lw = -1e300;
        for (int i = 0; i < N; ++i) {
            double lw = std::log(std::max(particles_[static_cast<size_t>(i)].weight, 1e-300));
            for (int j = 0; j < num_lm; ++j) {
                const double dx = landmarks[j].x - particles_[static_cast<size_t>(i)].x;
                const double dy = landmarks[j].y - particles_[static_cast<size_t>(i)].y;
                const double err = ranges[j] - std::hypot(dx, dy);
                lw -= err * err * inv_2var;
            }
            log_w[static_cast<size_t>(i)] = lw;
            if (lw > max_lw) max_lw = lw;
        }

        double w_sum = 0.0;
        for (int i = 0; i < N; ++i) {
            const double w = std::exp(log_w[static_cast<size_t>(i)] - max_lw);
            particles_[static_cast<size_t>(i)].weight = w;
            w_sum += w;
        }
        double sum_sq = 0.0;
        for (int i = 0; i < N; ++i) {
            particles_[static_cast<size_t>(i)].weight =
                (w_sum > 1e-300) ? (particles_[static_cast<size_t>(i)].weight / w_sum)
                                 : (1.0 / static_cast<double>(N));
            const double w = particles_[static_cast<size_t>(i)].weight;
            sum_sq += w * w;
        }
        const double n_eff = 1.0 / sum_sq;
        if (n_eff < 0.5 * static_cast<double>(N)) {
            systematic_resample();
        }
    }

    void systematic_resample() {
        std::array<double, N> cdf{};
        double acc = 0.0;
        for (int i = 0; i < N; ++i) {
            acc += particles_[static_cast<size_t>(i)].weight;
            cdf[static_cast<size_t>(i)] = acc;
        }
        cdf[N - 1] = 1.0;

        const double step = 1.0 / static_cast<double>(N);
        std::uniform_real_distribution<double> ur(0.0, step);
        const double r = ur(rng_);

        std::array<Particle, N> resampled{};
        int idx = 0;
        for (int i = 0; i < N; ++i) {
            const double u = r + static_cast<double>(i) * step;
            while (idx < N - 1 && u > cdf[static_cast<size_t>(idx)]) {
                ++idx;
            }
            resampled[static_cast<size_t>(i)] = particles_[static_cast<size_t>(idx)];
            resampled[static_cast<size_t>(i)].weight = step;
        }
        particles_ = resampled;
    }

    Pose2D estimate() const {
        double x = 0.0, y = 0.0, s = 0.0, c = 0.0;
        for (const auto& p : particles_) {
            x += p.weight * p.x;
            y += p.weight * p.y;
            s += p.weight * std::sin(p.theta);
            c += p.weight * std::cos(p.theta);
        }
        return {x, y, std::atan2(s, c)};
    }

    const std::array<Particle, N>& particles() const { return particles_; }

private:
    std::array<Particle, N> particles_{};
    std::mt19937 rng_;
};

}  // namespace rfs::localization
