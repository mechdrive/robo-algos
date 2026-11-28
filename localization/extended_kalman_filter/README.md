# Extended Kalman Filter (EKF) Landmark Localization

![EKF Localization Demo](assets/demo.gif)

## What Is This?

The **Extended Kalman Filter (EKF)** estimates a 2D mobile robot pose $\mathbf{x} = [x, y, \theta]^T$ under nonlinear differential-drive motion and nonlinear range-bearing landmark observations by linearizing around the current state estimate using analytical Jacobians.

## How to Run

```bash
python localization/extended_kalman_filter/python/extended_kalman_filter.py
python localization/extended_kalman_filter/python/extended_kalman_filter.py --no-show --save-gif localization/extended_kalman_filter/assets/demo.gif
pytest localization/extended_kalman_filter/python/test_extended_kalman_filter.py -v
```
