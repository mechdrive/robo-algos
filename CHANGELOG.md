# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- **Phase 1 (Foundations):** `transforms_2d`, `forward_kinematics_2dof`, `inverse_kinematics_2dof`, `pid`, shared `common/` Python & C++17 utilities, CI workflow, and issue templates
- **Phase 2 (Path Planning):** `GridMap` (Python + fixed-capacity C++), `dijkstra`, `astar` (Euclidean vs Manhattan), `rrt`, and `rrt_star` with rewiring & cost convergence
- **Phase 3 (State Estimation):** `kalman_filter_1d`, `kalman_filter_2d` (Joseph form + covariance ellipses), `extended_kalman_filter`, and `particle_filter` (systematic resampling)
- **Phase 4 (Tracking & 6-DOF Kinematics):** `pure_pursuit`, `stanley`, `dh_parameters`, and `jacobian_ik_6dof` (Damped Least Squares + 3D animation)
- **Phase 5 (Advanced, Benchmarks & Bindings):** `dynamic_window_approach`, `ekf_slam`, Python vs C++ benchmark harness (`benchmarks/`), and `pybind11` bindings (`bindings/`)
- **Phase 6 (Hardware Demos):** STM32/ESP32 MPU6050 IMU Kalman filter, quadrature-encoder PID motor control, and 2WD differential odometry + Pure Pursuit firmware & host tests
- Interactive reference report at `docs/project_report.html`
