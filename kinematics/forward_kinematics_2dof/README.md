# Forward Kinematics — 2-DOF Planar Arm

![2-DOF Forward Kinematics Demo](assets/demo.gif)

## Description

This module implements **forward kinematics** for a two-degree-of-freedom (2-DOF) planar robot arm. Given joint angles $(q_1, q_2)$ and link lengths $(L_1, L_2)$, it computes the Cartesian position of every joint and the end-effector.

```
              End-Effector (x_e, y_e)
             /
            / L2
           /
  Joint 1 (x_1, y_1)
         /
        / L1
       /
 Base (0, 0)
```

### Kinematic Equations

```
x₁ = L₁ · cos(q₁)
y₁ = L₁ · sin(q₁)

x_e = L₁ · cos(q₁) + L₂ · cos(q₁ + q₂)
y_e = L₁ · sin(q₁) + L₂ · sin(q₁ + q₂)
```

## Repository Layout

```
forward_kinematics_2dof/
├── README.md
├── THEORY.md
├── python/
│   ├── forward_kinematics.py          # Python implementation + animation
│   └── test_forward_kinematics.py     # pytest suite
└── cpp/
    ├── forward_kinematics.hpp         # C++ header
    ├── forward_kinematics.cpp         # C++ implementation
    ├── main.cpp                       # Demo program
    ├── test_forward_kinematics.cpp    # Google Test suite
    └── CMakeLists.txt                 # Build system
```

## How to Run

### Python

```bash
# Run the animated demo (requires matplotlib & numpy)
python python/forward_kinematics.py

# Run tests
pytest python/test_forward_kinematics.py -v
```

### C++

```bash
cd cpp
mkdir build && cd build
cmake ..
cmake --build .

# Run the demo
./fk_demo

# Run the tests
./fk_tests
```

## Dependencies

| Language | Runtime / Library           |
|----------|-----------------------------|
| Python   | Python ≥ 3.8, NumPy, Matplotlib, pytest |
| C++      | C++17, CMake ≥ 3.14, Google Test (fetched automatically) |
