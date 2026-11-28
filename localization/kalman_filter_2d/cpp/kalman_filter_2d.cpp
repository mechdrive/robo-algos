/// @file kalman_filter_2d.cpp
/// @brief Implementation of 2D constant-velocity Kalman Filter.

#include "kalman_filter_2d.hpp"

namespace rfs::localization {

KalmanFilter2D::KalmanFilter2D(double dt, double process_var, double meas_var)
    : dt_(dt),
      x_(Eigen::Vector4d::Zero()),
      P_(Eigen::Matrix4d::Identity() * 5.0),
      F_(Eigen::Matrix4d::Identity()),
      H_(Eigen::Matrix<double, 2, 4>::Zero()),
      Q_(Eigen::Matrix4d::Zero()),
      R_(Eigen::Matrix2d::Identity() * meas_var) {
    F_(0, 2) = dt_;
    F_(1, 3) = dt_;

    H_(0, 0) = 1.0;
    H_(1, 1) = 1.0;

    const double dt2 = dt_ * dt_;
    const double dt3 = dt2 * dt_;
    const double dt4 = dt3 * dt_;

    Q_(0, 0) = 0.25 * dt4;
    Q_(0, 2) = 0.5 * dt3;
    Q_(1, 1) = 0.25 * dt4;
    Q_(1, 3) = 0.5 * dt3;
    Q_(2, 0) = 0.5 * dt3;
    Q_(2, 2) = dt2;
    Q_(3, 1) = 0.5 * dt3;
    Q_(3, 3) = dt2;
    Q_ *= process_var;
}

void KalmanFilter2D::set_state(const Eigen::Vector4d& x0, const Eigen::Matrix4d& P0) {
    x_ = x0;
    P_ = P0;
}

void KalmanFilter2D::predict() {
    x_ = F_ * x_;
    P_ = F_ * P_ * F_.transpose() + Q_;
}

Eigen::Vector4d KalmanFilter2D::update(const Eigen::Vector2d& z) {
    const Eigen::Vector2d y = z - H_ * x_;
    const Eigen::Matrix2d S = H_ * P_ * H_.transpose() + R_;
    const Eigen::Matrix<double, 4, 2> K = P_ * H_.transpose() * S.inverse();
    x_ = x_ + K * y;
    const Eigen::Matrix4d I_KH = Eigen::Matrix4d::Identity() - K * H_;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_ * K.transpose();
    return x_;
}

}  // namespace rfs::localization
