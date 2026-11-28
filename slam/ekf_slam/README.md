# 2D EKF-SLAM (Extended Kalman Filter SLAM)

![EKF-SLAM Demo](assets/demo.gif)

## What Is This?

**EKF-SLAM** jointly estimates the robot's 2D pose $[x, y, \theta]^T$ and a map of 2D landmark coordinates $[m_{1x}, m_{1y}, \dots, m_{Nx}, m_{Ny}]^T$ simultaneously in a single augmented state vector and covariance matrix, maintaining cross-correlations between the robot and every observed landmark.

## How to Run

```bash
python slam/ekf_slam/python/ekf_slam.py
python slam/ekf_slam/python/ekf_slam.py --no-show --save-gif slam/ekf_slam/assets/demo.gif
pytest slam/ekf_slam/python/test_ekf_slam.py -v
```
