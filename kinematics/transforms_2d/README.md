# 2D Rotation Matrices and Homogeneous Transforms

![2D Transforms Demo](assets/demo.gif)

## What Is This?

This module implements **2D rigid-body transformations** from scratch — the
mathematical foundation for describing how coordinate frames move and rotate in
a plane. It covers:

| Concept | Description |
|---|---|
| **Rotation matrix** | A 2×2 orthogonal matrix that rotates a vector by angle θ |
| **Homogeneous coordinates** | Embedding 2D points in 3D so rotation *and* translation can be expressed as a single matrix multiply |
| **Homogeneous transform** | The 3×3 matrix that combines rotation and translation |
| **Composition** | Chaining transforms: $T_{02} = T_{01} \cdot T_{12}$ |
| **Inverse** | Efficiently inverting a transform using $R^T$ |

Both **Python** and **C++** implementations are provided, together with unit
tests and an animated visualisation (Python).

## Repository Layout

```
transforms_2d/
├── README.md              ← You are here
├── THEORY.md              ← Full mathematical derivation
├── python/
│   ├── transforms_2d.py       ← Library + matplotlib animation
│   └── test_transforms_2d.py  ← pytest suite
└── cpp/
    ├── transforms_2d.hpp       ← Header (Eigen-based)
    ├── transforms_2d.cpp       ← Implementation
    ├── main.cpp                ← Demo binary
    ├── test_transforms_2d.cpp  ← GoogleTest suite
    └── CMakeLists.txt          ← Build system
```

## How to Run

### Python

```bash
# Install dependencies (once)
pip install numpy matplotlib pytest

# Run the animated demo
python python/transforms_2d.py

# Run the unit tests
pytest python/test_transforms_2d.py -v
```

### C++ (CMake + Eigen + GoogleTest)

```bash
cd cpp
mkdir build && cd build
cmake ..
cmake --build .

# Run the demo
./transforms_2d_demo

# Run the tests
ctest --output-on-failure
```

> **Prerequisites:** Eigen 3, GoogleTest (fetched automatically by CMake).

## See Also

- [THEORY.md](THEORY.md) — full derivation with proofs
