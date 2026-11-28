#pragma once
/// @file extended_kalman_filter.hpp
/// @brief Fixed-size Eigen EKF for 2D range-bearing landmark localization.

#include "math_utils.hpp"

#include <Eigen/Dense>

namespace rfs::localization {

struct Landmark2D {
    double x = 0.0;
    double y = 0.0;
};

class ExtendedKalmanFilter {
public:
    ExtendedKalmanFilter();

    void set_state(const Eigen::Vector3d& x0, const Eigen::Matrix3d& P0);
    void set_noise(const Eigen::Matrix3d& Q, const Eigen::Matrix2d& R);

    void predict(double v, double omega, double dt);
    void update_landmark(double z_range, double z_bearing, const Landmark2D& lm);

    const Eigen::Vector3d& state() const { return x_; }
    const Eigen::Matrix3d& covariance() const { return P_; }

private:
    Eigen::Vector3d x_;
    Eigen::Matrix3d P_;
    Eigen::Matrix3d Q_;
    Eigen::Matrix2d R_;
};

}  // namespace rfs::localization
