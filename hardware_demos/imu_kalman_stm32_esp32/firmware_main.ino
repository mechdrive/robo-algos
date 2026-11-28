// ESP32 / Arduino sketch running 100 Hz MPU6050 Kalman tilt fusion.
#include <Wire.h>
#include <math.h>
#include "imu_kalman.hpp"

constexpr uint8_t MPU6050_ADDR = 0x68;
rfs::hardware::IMUKalmanFilter kalman_pitch;
unsigned long last_us = 0;

void setup() {
    Serial.begin(115200);
    Wire.begin();
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B);  // PWR_MGMT_1
    Wire.write(0x00);  // wake up
    Wire.endTransmission(true);
    last_us = micros();
}

void loop() {
    const unsigned long now = micros();
    const float dt = static_cast<float>(now - last_us) * 1e-6f;
    if (dt < 0.01f) return;  // 100 Hz
    last_us = now;

    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, static_cast<uint8_t>(14), true);

    auto read16 = []() -> int16_t {
        return static_cast<int16_t>((Wire.read() << 8) | Wire.read());
    };
    const float ax = read16() / 16384.0f;
    const float ay = read16() / 16384.0f;
    const float az = read16() / 16384.0f;
    (void)read16();  // temperature
    const float gx_deg = read16() / 131.0f;
    (void)read16();
    (void)read16();

    const float accel_pitch = atan2f(ay, sqrtf(ax * ax + az * az));
    const float gyro_rate_rad = gx_deg * (3.14159265f / 180.0f);
    const float pitch_rad = kalman_pitch.update(accel_pitch, gyro_rate_rad, dt);

    Serial.print(accel_pitch * 57.2958f, 2);
    Serial.print(',');
    Serial.println(pitch_rad * 57.2958f, 2);
}
