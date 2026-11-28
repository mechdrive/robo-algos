/// @file extended_kalman_filter.cpp
/// @brief Implementation of 2D range-bearing Extended Kalman Filter.

#include "extended_kalman_filter.hpp"

#include <algorithm>
#include <cmath>

namespace rfs::localization {

ExtendedKalmanFilter::ExtendedKalmanFilter()
    : x_(Eigen::Vector3d::Zero()),
      P_(Eigen::Matrix3d::Identity() * 0.5),
      Q_(Eigen::Vector3d(0.02, 0.02, 0.01).asDiagonal()),
      R_(Eigen::Vector2d(0.15 * 0.15, deg2rad(3.0) * deg2rad(3.0)).asDiagonal()) {}

void ExtendedKalmanFilter::set_state(const Eigen::Vector3d& x0, const Eigen::Matrix3d& P0) {
    x_ = x0;
    P_ = P0;
}

void ExtendedKalmanFilter::set_noise(const Eigen::Matrix3d& Q, const Eigen::Matrix2d& R) {
    Q_ = Q;
    R_ = R;
}

void ExtendedKalmanFilter::predict(double v, double omega, double dt) {
    const double theta = x_(2);
    x_(0) += v * std::cos(theta) * dt;
    x_(1) += v * std::sin(theta) * dt;
    x_(2) = rfs::angle_wrap(theta + omega * dt);

    Eigen::Matrix3d G = Eigen::Matrix3d::Identity();
    G(0, 2) = -v * std::sin(theta) * dt;
    G(1, 2) = v * std::cos(theta) * dt;
    P_ = G * P_ * G.transpose() + Q_;
}

void ExtendedKalmanFilter::update_landmark(double z_range, double z_bearing, const Landmark2D& lm) {
    const double dx = lm.x - x_(0);
    const double dy = lm.y - x_(1);
    const double q = std::max(dx * dx + dy * dy, 1e-12);
    const double r_pred = std::sqrt(q);
    const double b_pred = rfs::angle_wrap(std::atan2(dy, dx) - x_(2));

    Eigen::Vector2d y;
    y(0) = z_range - r_pred;
    y(1) = rfs::angle_wrap(z_bearing - b_pred);

    Eigen::Matrix<double, 2, 3> H;
    H << -dx / r_pred, -dy / r_pred, 0.0,
          dy / q,      -dx / q,     -1.0;

    const Eigen::Matrix2d S = H * P_ * H.transpose() + R_;
    const Eigen::Matrix<double, 3, 2> K = P_ * H.transpose() * S.inverse();

    x_ += K * y;
    x_(2) = rfs::angle_wrap(x_(2));

    const Eigen::Matrix3d I_KH = Eigen::Matrix3d::Identity() - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_ * K.transpose();
}

}  // namespace rfs::localization
