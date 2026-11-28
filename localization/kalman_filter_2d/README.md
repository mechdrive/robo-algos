# 2D Constant-Velocity Kalman Filter

![2D Kalman Filter Demo](assets/demo.gif)

## What Is This?

Estimates a robot's 2D position and velocity $\mathbf{x} = [x, y, v_x, v_y]^T$ from noisy 2D position measurements $\mathbf{z} = [x, y]^T$ using a linear constant-velocity motion model and Joseph-form covariance updates.

## How to Run

```bash
python localization/kalman_filter_2d/python/kalman_filter_2d.py
python localization/kalman_filter_2d/python/kalman_filter_2d.py --no-show --save-gif localization/kalman_filter_2d/assets/demo.gif
pytest localization/kalman_filter_2d/python/test_kalman_filter_2d.py -v
```
