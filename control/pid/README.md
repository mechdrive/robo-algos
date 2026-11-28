# PID Controller

![PID Step Response](assets/pid_step_response.png)

A complete **Proportional-Integral-Derivative (PID)** controller implementation with anti-windup and output saturation, provided in both Python and C++.

## Overview

The PID controller computes a control signal as:

$$u(t) = K_p \, e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}$$

where $e(t) = \text{setpoint} - \text{measurement}$ is the tracking error.

### Features

- **Proportional (P)**: Reacts to the current error
- **Integral (I)**: Eliminates steady-state error by accumulating past errors
- **Derivative (D)**: Dampens oscillations by anticipating future error
- **Anti-windup**: Clamps the integral term to prevent saturation-induced wind-up
- **Output saturation**: Limits the control output to a configurable range

## Step Response Demo

Run the Python demo to see P, PI, and PID controllers applied to a first-order plant:

```bash
cd python
pip install numpy matplotlib
python pid.py
```

This produces a plot showing:

1. **P-only** controller — fast response but steady-state error persists
2. **PI** controller — eliminates steady-state error but may overshoot
3. **PID** controller — eliminates steady-state error with reduced overshoot and faster settling

### Expected Output

```
Step Response Comparison
────────────────────────
P-only   : Kp=2.0, Ki=0.0, Kd=0.0  → steady-state error remains
PI       : Kp=2.0, Ki=1.0, Kd=0.0  → error eliminated, some overshoot
PID      : Kp=2.0, Ki=1.0, Kd=0.5  → error eliminated, less overshoot
```

## Tuning Parameters

| Parameter | Symbol | Effect of Increasing |
|-----------|--------|----------------------------------------------|
| Proportional Gain | $K_p$ | Faster response, more oscillation |
| Integral Gain | $K_i$ | Eliminates steady-state error, may overshoot |
| Derivative Gain | $K_d$ | Reduces overshoot, sensitive to noise |
| Sample Time | $\Delta t$ | Affects discrete integration/differentiation |
| Output Min/Max | — | Saturates control output |
| Integral Max | — | Anti-windup: limits integral accumulation |

### Quick Tuning Guide (Manual)

1. Set $K_i = 0$, $K_d = 0$.
2. Increase $K_p$ until the system oscillates steadily (the **ultimate gain** $K_u$).
3. Measure the **ultimate period** $T_u$ of the oscillation.
4. Apply Ziegler-Nichols rules (see [THEORY.md](./THEORY.md)).

## Project Structure

```
pid/
├── README.md          # This file
├── THEORY.md          # Mathematical background
├── python/            # Python PID implementation + demo & tests
│   ├── pid.py         # Python PID implementation + demo
│   └── test_pid.py    # pytest test suite
└── cpp/
    ├── pid.hpp        # C++ header (embedded-friendly)
    ├── pid.cpp        # C++ implementation
    ├── main.cpp       # C++ demo
    ├── test_pid.cpp   # GoogleTest test suite
    └── CMakeLists.txt # Build configuration
```

## Running Tests

### Python

```bash
cd python
pip install pytest numpy matplotlib
pytest test_pid.py -v
```

### C++

```bash
cd cpp
mkdir build && cd build
cmake ..
cmake --build .
ctest --output-on-failure
```
