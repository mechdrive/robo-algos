"""Python reference twin & tests for the MCU 2-state MPU6050 Kalman filter."""

from __future__ import annotations

import math
from typing import Tuple

import numpy as np


class IMUKalmanFilter:
    """2-state [angle, gyro_bias] Kalman filter matching imu_kalman.hpp."""

    def __init__(
        self,
        q_angle: float = 0.001,
        q_bias: float = 0.003,
        r_measure: float = 0.03,
    ) -> None:
        self.q_angle = q_angle
        self.q_bias = q_bias
        self.r_measure = r_measure
        self.angle = 0.0
        self.bias = 0.0
        self.p = np.zeros((2, 2), dtype=float)

    def update(self, accel_angle_rad: float, gyro_rate_rad_s: float, dt: float) -> float:
        rate = gyro_rate_rad_s - self.bias
        self.angle += dt * rate
        self.p[0, 0] += dt * (dt * self.p[1, 1] - self.p[0, 1] - self.p[1, 0] + self.q_angle)
        self.p[0, 1] -= dt * self.p[1, 1]
        self.p[1, 0] -= dt * self.p[1, 1]
        self.p[1, 1] += self.q_bias * dt

        y = accel_angle_rad - self.angle
        s = self.p[0, 0] + self.r_measure
        k0 = self.p[0, 0] / s
        k1 = self.p[1, 0] / s

        self.angle += k0 * y
        self.bias += k1 * y

        p00, p01 = self.p[0, 0], self.p[0, 1]
        self.p[0, 0] -= k0 * p00
        self.p[0, 1] -= k0 * p01
        self.p[1, 0] -= k1 * p00
        self.p[1, 1] -= k1 * p01
        return self.angle


def simulate_mpu6050(seed: int = 42) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Simulate 5 seconds of 100 Hz MPU6050 tilt with gyro bias drift."""
    rng = np.random.default_rng(seed)
    kf = IMUKalmanFilter()
    true_bias = 0.05
    dt = 0.01
    n = 500
    truth = np.zeros(n)
    acc = np.zeros(n)
    est = np.zeros(n)
    ang = 0.0
    for k in range(n):
        rate = 0.4 * math.cos(0.02 * k)
        ang += rate * dt
        z_acc = ang + float(rng.normal(0.0, 0.08))
        z_gyro = rate + true_bias + float(rng.normal(0.0, 0.01))
        truth[k] = ang
        acc[k] = z_acc
        est[k] = kf.update(z_acc, z_gyro, dt)
    return truth, acc, est, kf.bias


def test_imu_kalman_tracks_and_estimates_bias() -> None:
    """IMU Kalman filter reduces accelerometer noise and tracks gyro bias."""
    truth, acc, est, bias_est = simulate_mpu6050(seed=42)
    rmse_acc = float(np.sqrt(np.mean((acc[100:] - truth[100:]) ** 2)))
    rmse_est = float(np.sqrt(np.mean((est[100:] - truth[100:]) ** 2)))
    assert rmse_est < rmse_acc * 0.5
    assert abs(bias_est - 0.05) < 0.025
