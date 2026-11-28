# RRT* (Optimal Rapidly-exploring Random Tree)

![RRT* Cost Convergence Demo](assets/demo.gif)

## What Is This?

**RRT\*** improves upon RRT by achieving **asymptotic optimality**:
1. **Best-parent selection:** Connects a new sample $q_{\text{new}}$ to whichever collision-free neighbor in radius $r_n$ minimizes total cost from $q_{\text{start}}$.
2. **Rewiring:** Checks if nearby existing nodes achieve a lower cost by routing *through* $q_{\text{new}}$, continuously straightening and shortening paths as iterations increase.

## How to Run

### Python

```bash
python path_planning/rrt_star/python/rrt_star.py
python path_planning/rrt_star/python/rrt_star.py --no-show --save-gif path_planning/rrt_star/assets/demo.gif
pytest path_planning/rrt_star/python/test_rrt_star.py -v
```

### C++

```bash
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure -R rrt_star
```
