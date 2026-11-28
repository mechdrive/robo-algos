# Inverse Kinematics — 2-DOF Planar Arm (Analytical)

![2-DOF Inverse Kinematics Demo](assets/demo.gif)

## Overview

Inverse kinematics (IK) answers the question: *given a desired end-effector
position (x, y), what joint angles (q₁, q₂) place the tool tip there?*

For the **2-DOF planar revolute arm** with link lengths **L₁** and **L₂**, an
**analytical (closed-form)** solution exists. Because the elbow can bend in two
directions, there are generally **two valid solutions** — commonly called
**elbow-up** and **elbow-down**.

```
         Elbow-Up                        Elbow-Down
            •  (x,y)                        •  (x,y)
           /  \                            / \
     L₂  /    \ L₁                  L₁  /   \ L₂
         /      \                       /     \
        • joint₂ \                     / joint₂•
                   • base             • base
```

## Key Formulae

| Step | Formula |
|------|---------|
| Reachability | \|L₁ − L₂\| ≤ √(x² + y²) ≤ L₁ + L₂ |
| cos q₂ | (x² + y² − L₁² − L₂²) / (2 L₁ L₂) |
| q₂ | atan2(±√(1 − cos²q₂), cos q₂) |
| q₁ | atan2(y, x) − atan2(L₂ sin q₂, L₁ + L₂ cos q₂) |

## Directory Layout

```
inverse_kinematics_2dof/
├── README.md                        ← this file
├── THEORY.md                        ← full derivation
├── python/
│   ├── inverse_kinematics.py        ← Python implementation + animation
│   └── test_inverse_kinematics.py   ← pytest suite
└── cpp/
    ├── inverse_kinematics.hpp       ← C++ header
    ├── inverse_kinematics.cpp       ← C++ implementation
    ├── main.cpp                     ← demo program
    ├── test_inverse_kinematics.cpp  ← Google Test suite
    └── CMakeLists.txt               ← build config
```

## Quick Start

### Python

```bash
cd python
python inverse_kinematics.py          # runs the matplotlib animation
pytest test_inverse_kinematics.py -v  # runs the test suite
```

### C++

```bash
cd cpp
cmake -B build && cmake --build build
./build/ik_demo
./build/ik_tests
```

## Two-Solution Visualisation

For a reachable target the arm can fold two ways:

```
  Elbow-Up (q₂ > 0)              Elbow-Down (q₂ < 0)

        (x,y)                          (x,y)
       ╱     ╲                        ╱     ╲
  L₂ ╱       ╲ L₁               L₁ ╱       ╲ L₂
    ╱           ╲                  ╱           ╲
  elbow        base              base        elbow
```

When the target lies exactly on the workspace boundary (distance = L₁ + L₂ or
|L₁ − L₂|), the two solutions collapse into **one** (a singularity).

## References

- Craig, *Introduction to Robotics*, Ch. 4
- Spong, Hutchinson & Vidyasagar, *Robot Modeling and Control*, Ch. 3
- Lynch & Park, *Modern Robotics*, Ch. 6
