# Dynamic Window Approach (DWA)

![DWA Obstacle Avoidance Demo](assets/demo.gif)

## What Is This?

The **Dynamic Window Approach (DWA)** is a real-time local obstacle-avoidance planner in velocity space $(v, \omega)$. It restricts candidate velocities to those dynamically reachable within the next control cycle, rolls out circular-arc trajectories, discards colliding pairs, and selects the $(v, \omega)$ maximizing goal heading, obstacle clearance, and forward speed.

## How to Run

```bash
python path_planning/dynamic_window_approach/python/dynamic_window_approach.py
python path_planning/dynamic_window_approach/python/dynamic_window_approach.py --no-show --save-gif path_planning/dynamic_window_approach/assets/demo.gif
pytest path_planning/dynamic_window_approach/python/test_dynamic_window_approach.py -v
```
