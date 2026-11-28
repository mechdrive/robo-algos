#pragma once
/// @file ekf_slam.hpp
/// @brief Fixed-capacity embedded-friendly Eigen 2D EKF-SLAM (zero dynamic allocation).

#include "math_utils.hpp"

#include <Eigen/Dense>
#include <array>

namespace rfs::slam {

template <int MaxLandmarks>
class EKFSLAM {
public:
    static constexpr int DIM = 3 + 2 * MaxLandmarks;
    using StateVec = Eigen::Matrix<double, DIM, 1>;
    using CovMat = Eigen::Matrix<double, DIM, DIM>;

    EKFSLAM() { reset(); }

    void reset() {
        mu_.setZero();
        P_.setIdentity();
        P_ *= 1e6;
        P_.template block<3, 3>(0, 0) = Eigen::Vector3d(0.05, 0.05, 0.02).asDiagonal();
        observed_.fill(false);
        Q_ = Eigen::Vector3d(0.02, 0.02, 0.01).asDiagonal();
        R_ = Eigen::Vector2d(0.15 * 0.15, deg2rad(3.0) * deg2rad(3.0)).asDiagonal();
    }

    void predict(double v, double omega, double dt) {
        const double theta = mu_(2);
        mu_(0) += v * std::cos(theta) * dt;
        mu_(1) += v * std::sin(theta) * dt;
        mu_(2) = rfs::angle_wrap(theta + omega * dt);

        Eigen::Matrix3d Gr = Eigen::Matrix3d::Identity();
        Gr(0, 2) = -v * std::sin(theta) * dt;
        Gr(1, 2) = v * std::cos(theta) * dt;

        P_.template block<3, 3>(0, 0) =
            Gr * P_.template block<3, 3>(0, 0) * Gr.transpose() + Q_;
        if constexpr (MaxLandmarks > 0) {
            P_.template block<3, 2 * MaxLandmarks>(0, 3) =
                Gr * P_.template block<3, 2 * MaxLandmarks>(0, 3);
            P_.template block<2 * MaxLandmarks, 3>(3, 0) =
                P_.template block<3, 2 * MaxLandmarks>(0, 3).transpose();
        }
    }

    void update(int lm_id, double z_range, double z_bearing) {
        if (lm_id < 0 || lm_id >= MaxLandmarks) return;
        const int idx = 3 + 2 * lm_id;

        if (!observed_[static_cast<size_t>(lm_id)]) {
            const double ang = rfs::angle_wrap(mu_(2) + z_bearing);
            mu_(idx) = mu_(0) + z_range * std::cos(ang);
            mu_(idx + 1) = mu_(1) + z_range * std::sin(ang);
            observed_[static_cast<size_t>(lm_id)] = true;
        }

        const double dx = mu_(idx) - mu_(0);
        const double dy = mu_(idx + 1) - mu_(1);
        const double q = std::max(dx * dx + dy * dy, 1e-12);
        const double sqrt_q = std::sqrt(q);

        Eigen::Vector2d y;
        y(0) = z_range - sqrt_q;
        y(1) = rfs::angle_wrap(z_bearing - rfs::angle_wrap(std::atan2(dy, dx) - mu_(2)));

        Eigen::Matrix<double, 2, DIM> H = Eigen::Matrix<double, 2, DIM>::Zero();
        H(0, 0) = -dx / sqrt_q;
        H(0, 1) = -dy / sqrt_q;
        H(0, idx) = dx / sqrt_q;
        H(0, idx + 1) = dy / sqrt_q;

        H(1, 0) = dy / q;
        H(1, 1) = -dx / q;
        H(1, 2) = -1.0;
        H(1, idx) = -dy / q;
        H(1, idx + 1) = dx / q;

        const Eigen::Matrix2d S = H * P_ * H.transpose() + R_;
        const Eigen::Matrix<double, DIM, 2> K = P_ * H.transpose() * S.inverse();

        mu_ += K * y;
        mu_(2) = rfs::angle_wrap(mu_(2));
        const CovMat I_KH = CovMat::Identity() - K * H;
        P_ = I_KH * P_ * I_KH.transpose() + K * R_ * K.transpose();
    }

    const StateVec& state() const { return mu_; }
    const CovMat& covariance() const { return P_; }

private:
    StateVec mu_;
    CovMat P_;
    std::array<bool, MaxLandmarks> observed_{};
    Eigen::Matrix3d Q_;
    Eigen::Matrix2d R_;
};

}  // namespace rfs::slam
