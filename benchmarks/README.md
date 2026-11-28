# Python vs C++ Performance Benchmarks

![Python Benchmarks Summary](assets/python_benchmarks.png)

## Overview

Benchmarks every core robotics algorithm across Kinematics, Control, Path Planning, State Estimation, Path Tracking, and SLAM to compare pure-Python / NumPy execution against embedded-friendly C++17 (`-O3`).

## How to Run

### Python Benchmarks

```bash
python benchmarks/run_benchmarks.py --no-show
pytest benchmarks/test_benchmarks.py -v
```

### C++ Benchmarks

```bash
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build --target cpp_benchmarks
./build/benchmarks/cpp/cpp_benchmarks
```

If `cpp_benchmarks` is built under `build/benchmarks/cpp/`, `run_benchmarks.py` automatically detects it, compares C++ vs Python timings, and computes speedup ratios in `benchmarks/results.csv`.
