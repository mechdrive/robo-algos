# Particle Filter (Monte Carlo Localization)

![Particle Filter Demo](assets/demo.gif)

## What Is This?

A **Particle Filter** (Sequential Monte Carlo) represents the robot's pose belief as $N$ weighted samples (particles) $[x_i, y_i, \theta_i]^T$, enabling global localization and non-Gaussian / multimodal tracking via prediction, landmark likelihood weighting, and **low-variance systematic resampling**.

## How to Run

```bash
python localization/particle_filter/python/particle_filter.py
python localization/particle_filter/python/particle_filter.py --no-show --save-gif localization/particle_filter/assets/demo.gif
pytest localization/particle_filter/python/test_particle_filter.py -v
```
