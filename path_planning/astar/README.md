# A* Search (2D Occupancy Grid)

![A* Exploration Demo](assets/demo.gif)

## What Is This?

**A\*** extends Dijkstra's algorithm by adding a heuristic estimate $h(n)$ of the remaining cost to the goal, ordering the priority queue by $f(n) = g(n) + h(n)$. With an admissible heuristic, A\* finds the same optimal path as Dijkstra while expanding significantly fewer nodes.

## Heuristic Comparison (20×20 Barrier Map)

| Heuristic | Optimal on 8-connected grid? | Explored Cells | Notes |
| :--- | :---: | :---: | :--- |
| Euclidean ($h = r\sqrt{\Delta x^2 + \Delta y^2}$) | ✅ Yes (admissible) | Fewer than Dijkstra | Matches Dijkstra path cost exactly |
| Octile ($h = r(\max(\Delta x, \Delta y) + (\sqrt{2}-1)\min(\Delta x, \Delta y))$) | ✅ Yes (tightest 8-way) | Fewest optimal | Tight lower bound on 8-connected grids |
| Manhattan ($h = r(|\Delta x| + |\Delta y|)$) | ⚠️ 4-way only | Fastest greedily | Overestimates diagonal moves ($\sqrt{2} < 2$), may be slightly suboptimal on 8-way grids |

## How to Run

### Python

```bash
python path_planning/astar/python/astar.py
python path_planning/astar/python/astar.py --no-show --save-gif path_planning/astar/assets/demo.gif
pytest path_planning/astar/python/test_astar.py -v
```

### C++

```bash
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure -R astar
```
