# RRT (Rapidly-exploring Random Tree)

![RRT Tree Growth Demo](assets/demo.gif)

## What Is This?

**RRT** is a sampling-based motion planner for continuous configuration spaces. Starting from $q_{\text{start}}$, it incrementally grows a space-filling tree by sampling random points (with occasional goal bias) and steering from the nearest existing tree vertex by at most a step size $\Delta q$.

## How to Run

### Python

```bash
python path_planning/rrt/python/rrt.py
python path_planning/rrt/python/rrt.py --no-show --save-gif path_planning/rrt/assets/demo.gif
pytest path_planning/rrt/python/test_rrt.py -v
```

### C++

```bash
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure -R rrt
```
