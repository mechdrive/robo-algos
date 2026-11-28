# Pure Pursuit Path Tracking Controller

![Pure Pursuit Demo](assets/demo.gif)

## What Is This?

**Pure Pursuit** is a geometric path-tracking controller that calculates the steering angle $\delta$ needed to fit a circular arc from the vehicle's rear axle to a **lookahead point** $(x_L, y_L)$ at distance $L_d$ ahead on the reference path.

## How to Run

```bash
python path_tracking/pure_pursuit/python/pure_pursuit.py
python path_tracking/pure_pursuit/python/pure_pursuit.py --no-show --save-gif path_tracking/pure_pursuit/assets/demo.gif
pytest path_tracking/pure_pursuit/python/test_pure_pursuit.py -v
```
