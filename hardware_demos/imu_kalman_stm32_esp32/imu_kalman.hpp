#pragma once
/// @file imu_kalman.hpp
/// @brief Zero-allocation 2-state [angle, gyro_bias] Kalman filter for STM32/ESP32 + MPU6050.

namespace rfs::hardware {

class IMUKalmanFilter {
public:
    IMUKalmanFilter(float q_angle = 0.001f,
                    float q_bias = 0.003f,
                    float r_measure = 0.03f)
        : q_angle_(q_angle),
          q_bias_(q_bias),
          r_measure_(r_measure),
          angle_(0.0f),
          bias_(0.0f) {
        p_[0][0] = 0.0f;
        p_[0][1] = 0.0f;
        p_[1][0] = 0.0f;
        p_[1][1] = 0.0f;
    }

    float update(float accel_angle_rad, float gyro_rate_rad_s, float dt) {
        // 1. Predict
        const float rate = gyro_rate_rad_s - bias_;
        angle_ += dt * rate;

        p_[0][0] += dt * (dt * p_[1][1] - p_[0][1] - p_[1][0] + q_angle_);
        p_[0][1] -= dt * p_[1][1];
        p_[1][0] -= dt * p_[1][1];
        p_[1][1] += q_bias_ * dt;

        // 2. Innovation & Gain
        const float y = accel_angle_rad - angle_;
        const float s = p_[0][0] + r_measure_;
        const float k0 = p_[0][0] / s;
        const float k1 = p_[1][0] / s;

        // 3. State & Covariance Update
        angle_ += k0 * y;
        bias_ += k1 * y;

        const float p00 = p_[0][0];
        const float p01 = p_[0][1];
        p_[0][0] -= k0 * p00;
        p_[0][1] -= k0 * p01;
        p_[1][0] -= k1 * p00;
        p_[1][1] -= k1 * p01;

        return angle_;
    }

    float angle() const { return angle_; }
    float bias() const { return bias_; }

private:
    float q_angle_;
    float q_bias_;
    float r_measure_;
    float angle_;
    float bias_;
    float p_[2][2]{};
};

}  // namespace rfs::hardware
