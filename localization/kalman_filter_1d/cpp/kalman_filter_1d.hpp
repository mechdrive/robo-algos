#pragma once
/// @file kalman_filter_1d.hpp
/// @brief Embedded-friendly scalar 1D Kalman Filter (zero dynamic allocation).

namespace rfs::localization {

class KalmanFilter1D {
public:
    KalmanFilter1D(double x0 = 0.0,
                   double p0 = 1.0,
                   double q = 0.05,
                   double r = 1.0,
                   double a = 1.0,
                   double b = 1.0,
                   double c = 1.0);

    void predict(double u = 0.0);
    double update(double z);

    double state() const { return x_; }
    double variance() const { return p_; }

private:
    double x_;
    double p_;
    double q_;
    double r_;
    double a_;
    double b_;
    double c_;
};

}  // namespace rfs::localization
