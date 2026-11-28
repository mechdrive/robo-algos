#pragma once
/// @file dh_parameters.hpp
/// @brief Fixed-size Eigen standard Denavit-Hartenberg forward kinematics.

#include <array>
#include <cmath>
#include <Eigen/Dense>

namespace rfs::kinematics {

struct DHParam {
    double a = 0.0;
    double alpha = 0.0;
    double d = 0.0;
    double theta = 0.0;
};

inline Eigen::Matrix4d dh_transform(const DHParam& p) {
    const double ct = std::cos(p.theta);
    const double st = std::sin(p.theta);
    const double ca = std::cos(p.alpha);
    const double sa = std::sin(p.alpha);

    Eigen::Matrix4d T;
    T << ct, -st * ca,  st * sa, p.a * ct,
         st,  ct * ca, -ct * sa, p.a * st,
         0.0, sa,       ca,      p.d,
         0.0, 0.0,      0.0,     1.0;
    return T;
}

template <size_t N>
std::array<Eigen::Matrix4d, N + 1> forward_kinematics_dh(const std::array<DHParam, N>& table) {
    std::array<Eigen::Matrix4d, N + 1> frames;
    frames[0] = Eigen::Matrix4d::Identity();
    for (size_t i = 0; i < N; ++i) {
        frames[i + 1] = frames[i] * dh_transform(table[i]);
    }
    return frames;
}

}  // namespace rfs::kinematics
