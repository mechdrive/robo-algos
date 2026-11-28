# Hardware Demos (STM32 / ESP32)

Embedded firmware sketches, zero-allocation C++17 core headers, wiring tables, and host verification suites demonstrating the algorithms running on microcontroller hardware:

1. [`imu_kalman_stm32_esp32/`](imu_kalman_stm32_esp32/README.md) — MPU6050 6-axis IMU pitch/roll Kalman filter with gyro bias estimation.
2. [`pid_motor_encoder/`](pid_motor_encoder/README.md) — Closed-loop DC motor RPM control using quadrature encoder interrupts and `rfs::control::PIDController`.
3. [`odometry_pure_pursuit_2wd/`](odometry_pure_pursuit_2wd/README.md) — 2WD differential-drive wheel odometry + Pure Pursuit waypoint follower.

> **Design Note:** All embedded headers avoid dynamic memory (`new`/`delete`, growing `std::vector`) and Eigen dependencies so they drop directly into Arduino/ESP-IDF or STM32CubeIDE projects while still running under host `ctest` and Python parity tests.
