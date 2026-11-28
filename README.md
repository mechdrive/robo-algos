# Robo-Algos (`robo-algos`)

[![CI](https://github.com/mechdrive/robo-algos/actions/workflows/ci.yml/badge.svg)](https://github.com/mechdrive/robo-algos/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-blue.svg)](https://www.python.org/downloads/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)](https://isocpp.org/)

> **Robotics algorithms that run on your laptop AND on a microcontroller.**

**Robo-Algos** (`robo-algos`) is a clean, self-contained educational and engineering repository implementing core robotics algorithms from first principles. Every module pairs readable **Python** prototypes and visualizations with **C++17** embedded-friendly implementations, rigorous **math derivations**, and automated **unit tests**.

---

## What This Repo Offers

- **Dual Python + C++17 Implementations:** Prototype and visualize quickly in Python (`numpy`, `matplotlib`, `scipy`), then deploy deterministic, low-overhead C++17 code suitable for real-time loops and microcontrollers.
- **First-Principles Math Derivations (`THEORY.md`):** Complete equations, coordinate conventions (SI units, radians), Jacobians, and complexity analysis—no black boxes.
- **Verified Unit Tests:** `pytest` suites for Python and GoogleTest/CTest suites for C++ validating analytical solutions, edge cases, and numerical stability.

---

## Algorithm Status

| Algorithm | Python | C++ | Theory | Tests |
| :--- | :---: | :---: | :---: | :---: |
| `transforms_2d` | ✅ | ✅ | ✅ | ✅ |
| `forward_kinematics_2dof` | ✅ | ✅ | ✅ | ✅ |
| `inverse_kinematics_2dof` | ✅ | ✅ | ✅ | ✅ |
| `pid` | ✅ | ✅ | ✅ | ✅ |
| `dijkstra` | ✅ | ✅ | ✅ | ✅ |
| `astar` | ✅ | ✅ | ✅ | ✅ |
| `rrt` | ✅ | ✅ | ✅ | ✅ |
| `rrt_star` | ✅ | ✅ | ✅ | ✅ |
| `kalman_filter_1d` | ✅ | ✅ | ✅ | ✅ |
| `kalman_filter_2d` | ✅ | ✅ | ✅ | ✅ |
| `extended_kalman_filter` | ✅ | ✅ | ✅ | ✅ |
| `particle_filter` | ✅ | ✅ | ✅ | ✅ |
| `pure_pursuit` | ✅ | ✅ | ✅ | ✅ |
| `stanley` | ✅ | ✅ | ✅ | ✅ |
| `dh_parameters` | ✅ | ✅ | ✅ | ✅ |
| `jacobian_ik_6dof` | ✅ | ✅ | ✅ | ✅ |
| `dynamic_window_approach` | ✅ | ✅ | ✅ | ✅ |
| `ekf_slam` | ✅ | ✅ | ✅ | ✅ |

### Additional Modules (Phases 5–6)

- **Benchmarks (`benchmarks/`):** ✅ Python vs C++17 timing harness + `results.csv` + summary chart
- **Python Bindings (`bindings/`):** ✅ `pybind11` C++ extension wrapper (`_rfs_cpp`)
- **Hardware Demos (`hardware_demos/`):** ✅ MPU6050 IMU Kalman Filter, Quadrature Encoder Motor PID, 2WD Differential Odometry + Pure Pursuit (ESP32/STM32 sketches + host tests)

---

## Quick Start

### 1. Clone the Repository

```bash
git clone https://github.com/mechdrive/robo-algos.git
cd robo-algos
```

### 2. Python Setup & Example

```bash
python -m venv .venv
source .venv/bin/activate   # On Windows: .venv\Scripts\activate
pip install -r requirements.txt

# Run Python test suite
pytest -v

# Run an example (e.g., PID controller demo)
python control/pid/python/pid.py --no-show
```

### 3. C++ Build & Tests

Requires a C++17 compiler, CMake, Eigen3 (`libeigen3-dev`), and GoogleTest (`libgtest-dev`).

```bash
cmake -B build -S .
cmake --build build
ctest --test-dir build --verbose
```

---

## Project Structure

Each algorithm follows a uniform, modular layout designed for side-by-side learning and testing:

```text
robo-algos/
├── .github/                  # CI workflows and issue templates
├── common/                   # Shared math, geometry, and vehicle utilities (Python + C++)
├── kinematics/               # 2D transforms, 2-DOF FK/IK, DH parameters, 6-DOF Jacobian IK
├── control/                  # PID and feedback controllers
├── path_planning/            # Grid & sampling-based planners (Dijkstra, A*, RRT, RRT*, DWA)
├── localization/             # Kalman filters, EKF, and Particle Filter
├── slam/                     # EKF-SLAM
├── path_tracking/            # Pure Pursuit and Stanley controllers
├── benchmarks/               # Python vs C++ performance comparisons
├── bindings/                 # Optional pybind11 C++ -> Python bindings
├── hardware_demos/           # STM32 / ESP32 sketches & host verification tests
├── docs/assets/              # Repository documentation assets
├── CMakeLists.txt            # Top-level C++ build configuration
├── pyproject.toml            # Pytest, Black, and Ruff configuration
├── requirements.txt          # Python dependencies
├── CONTRIBUTING.md           # Contribution guide & coding standards
└── LICENSE                   # MIT License
```

Every algorithm directory (`<category>/<algorithm>/`) follows a uniform, modular layout:

```text
<algorithm>/
├── README.md                 # Overview, API, and usage
├── THEORY.md                 # Mathematical derivations & complexity
├── python/                   # Implementation, animated demo, and pytest tests
├── cpp/                      # C++17 header/source, demo, and GoogleTest tests
└── assets/                   # Plots and animated GIFs
```

---

## How to Contribute

Contributions are warmly welcomed! Whether you want to tackle an unimplemented algorithm from the roadmap above or refine existing derivations and tests, please read [CONTRIBUTING.md](CONTRIBUTING.md) for our folder template, coding standards (PEP 8, C++17, SI units), and pull request workflow.

Please also review our [Code of Conduct](CODE_OF_CONDUCT.md).

---

## References

The implementations and derivations in this repository draw heavily from foundational robotics literature:

1. **Probabilistic Robotics** — Sebastian Thrun, Wolfram Burgard, and Dieter Fox
2. **Modern Robotics: Mechanics, Planning, and Control** — Kevin M. Lynch and Frank C. Park
3. **Introduction to Robotics: Mechanics and Control** — John J. Craig
4. **Planning Algorithms** — Steven M. LaValle

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
