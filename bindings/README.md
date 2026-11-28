# pybind11 Python Bindings for C++17 Core

Exposes high-performance C++17 implementations (`transforms_2d`, `forward_kinematics_2dof`, `inverse_kinematics_2dof`, `PIDController`, `KalmanFilter1D`) as a Python extension module `_rfs_cpp`.

## Building

Enable `-DBUILD_PYTHON_BINDINGS=ON` (requires `pybind11` installed via `pip install pybind11` or system package):

```bash
cmake -B build -S . -DBUILD_PYTHON_BINDINGS=ON
cmake --build build --target _rfs_cpp
```
