"""Unit tests for Dynamic Window Approach (DWA) local planner."""

import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from dynamic_window_approach import DWAConfig, dwa_control, simulate_dwa  # noqa: E402


def test_dwa_reaches_goal_without_collision() -> None:
    """DWA reaches the goal while maintaining obstacle clearance."""
    goal = (10.0, 10.0)
    hist, _, obstacles, cfg = simulate_dwa(goal=goal)
    final_dist = math.hypot(goal[0] - hist[-1, 0], goal[1] - hist[-1, 1])
    assert final_dist <= cfg.robot_radius + 0.15

    for state in hist:
        dists = np.linalg.norm(obstacles - state[:2], axis=1)
        assert float(np.min(dists)) >= cfg.robot_radius - 0.05


def test_dwa_respects_velocity_and_acceleration_bounds() -> None:
    """Chosen (v, w) stays inside dynamic window limits."""
    cfg = DWAConfig(max_speed=1.0, max_accel=1.0, dt=0.1)
    state = np.array([0.0, 0.0, 0.0, 0.2, 0.0], dtype=float)
    v, w, _ = dwa_control(state, (5.0, 0.0), np.empty((0, 2)), cfg)
    assert 0.2 - cfg.max_accel * cfg.dt - 1e-9 <= v <= 0.2 + cfg.max_accel * cfg.dt + 1e-9
    assert abs(w) <= cfg.max_yaw_rate + 1e-9


def test_dwa_steers_around_blocking_obstacle() -> None:
    """Obstacle directly ahead causes non-zero yaw rate or speed reduction."""
    cfg = DWAConfig()
    state = np.array([0.0, 0.0, 0.0, 0.8, 0.0], dtype=float)
    obstacles = np.array([[1.2, 0.0]], dtype=float)
    v, w, _ = dwa_control(state, (5.0, 0.0), obstacles, cfg)
    assert abs(w) > 1e-3 or v < 0.8
