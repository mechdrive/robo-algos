# Dijkstra's Algorithm (2D Occupancy Grid)

![Dijkstra Exploration Demo](assets/demo.gif)

## What Is This?

**Dijkstra's algorithm** finds the guaranteed shortest path between a start cell and a goal cell on a weighted 2D occupancy grid with non-negative edge costs. It expands nodes in order of lowest accumulated path cost $g(n)$ from the start.

## Repository Layout

```text
dijkstra/
├── README.md
├── THEORY.md
├── python/
│   ├── dijkstra.py
│   └── test_dijkstra.py
├── cpp/
│   ├── dijkstra.hpp
│   ├── dijkstra.cpp
│   ├── main.cpp
│   ├── test_dijkstra.cpp
│   └── CMakeLists.txt
└── assets/
    └── demo.gif
```

## How to Run

### Python

```bash
python path_planning/dijkstra/python/dijkstra.py
# Headless GIF generation:
python path_planning/dijkstra/python/dijkstra.py --no-show --save-gif path_planning/dijkstra/assets/demo.gif
pytest path_planning/dijkstra/python/test_dijkstra.py -v
```

### C++

```bash
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure -R dijkstra
```
