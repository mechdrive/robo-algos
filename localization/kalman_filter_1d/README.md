# 1D Kalman Filter

![1D Kalman Filter Demo](assets/demo.png)

## What Is This?

The **1D Kalman Filter** estimates a scalar state (such as 1D position or velocity) by optimally fusing noisy process predictions with noisy sensor measurements.

## How to Run

### Python

```bash
python localization/kalman_filter_1d/python/kalman_filter_1d.py
python localization/kalman_filter_1d/python/kalman_filter_1d.py --no-show --save localization/kalman_filter_1d/assets/demo.png
pytest localization/kalman_filter_1d/python/test_kalman_filter_1d.py -v
```

### C++

```bash
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure -R kalman_filter_1d
```
