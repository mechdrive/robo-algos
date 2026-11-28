/// @file kalman_filter_1d.cpp
/// @brief Implementation of 1D Kalman Filter.

#include "kalman_filter_1d.hpp"

namespace rfs::localization {

KalmanFilter1D::KalmanFilter1D(double x0, double p0, double q, double r,
                               double a, double b, double c)
    : x_(x0), p_(p0), q_(q), r_(r), a_(a), b_(b), c_(c) {}

void KalmanFilter1D::predict(double u) {
    x_ = a_ * x_ + b_ * u;
    p_ = (a_ * a_) * p_ + q_;
}

double KalmanFilter1D::update(double z) {
    const double innovation = z - c_ * x_;
    const double s = (c_ * c_) * p_ + r_;
    const double k = (p_ * c_) / s;
    x_ += k * innovation;
    p_ = (1.0 - k * c_) * p_;
    return x_;
}

}  // namespace rfs::localization
