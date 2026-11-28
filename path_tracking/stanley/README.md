# Stanley Path Tracking Controller

![Stanley vs Pure Pursuit Demo](assets/demo.gif)

## What Is This?

The **Stanley Controller** (used by Stanford's DARPA Grand Challenge winner *Stanley*) tracks a reference path using **front-axle** heading error $\psi_e$ plus a nonlinear cross-track feedback term $\operatorname{atan2}(k e, v + k_s)$, guaranteeing exponential convergence of lateral error to zero.

## How to Run

```bash
python path_tracking/stanley/python/stanley.py
python path_tracking/stanley/python/stanley.py --no-show --save-gif path_tracking/stanley/assets/demo.gif
pytest path_tracking/stanley/python/test_stanley.py -v
```
