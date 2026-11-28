#pragma once
/// @file kalman_filter_2d.hpp
/// @brief Fixed-size Eigen 2D Constant-Velocity Kalman Filter.

#include <Eigen/Dense>

namespace rfs::localization {

class KalmanFilter2D {
public:
    KalmanFilter2D(double dt = 0.1, double process_var = 0.25, double meas_var = 0.5);

    void set_state(const Eigen::Vector4d& x0, const Eigen::Matrix4d& P0);
    void predict();
    Eigen::Vector4d update(const Eigen::Vector2d& z);

    const Eigen::Vector4d& state() const { return x_; }
    const Eigen::Matrix4d& covariance() const { return P_; }

private:
    double dt_;
    Eigen::Vector4d x_;
    Eigen::Matrix4d P_;
    Eigen::Matrix4d F_;
    Eigen::Matrix<double, 2, 4> H_;
    Eigen::Matrix4d Q_;
    Eigen::Matrix2d R_;
};

}  // namespace rfs::localization
