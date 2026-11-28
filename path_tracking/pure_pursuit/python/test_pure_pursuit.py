"""Unit tests for Pure Pursuit controller."""

import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from pure_pursuit import PurePursuitController, simulate_pure_pursuit  # noqa: E402


def test_pure_pursuit_cte_decreases() -> None:
    """Cross-track error decreases from initial lateral offset and stays bounded."""
    _, traj, _, errs = simulate_pure_pursuit(init_pose=(0.0, -2.5, 0.0))
    assert errs[-1] < errs[0]
    assert float(np.mean(errs[len(errs) // 2 :])) < 0.6
    assert len(traj) > 10


def test_pure_pursuit_straight_line_zero_steer() -> None:
    """Aligned on a straight x-axis path yields near-zero steering angle."""
    path = np.column_stack([np.linspace(0.0, 20.0, 50), np.zeros(50)])
    ctrl = PurePursuitController(wheelbase=2.0, lookahead_base=2.0, lookahead_gain=0.0)
    delta, _, _ = ctrl.compute_steering(0.0, 0.0, 0.0, v=2.0, path=path)
    assert abs(delta) < 1e-9


def test_pure_pursuit_steering_clamped() -> None:
    """Large lateral heading offset saturates steering within max_steer."""
    path = np.column_stack([np.linspace(0.0, 10.0, 20), np.full(20, 5.0)])
    max_s = math.radians(30.0)
    ctrl = PurePursuitController(wheelbase=2.0, lookahead_base=1.5, max_steer=max_s)
    delta, _, _ = ctrl.compute_steering(0.0, 0.0, 0.0, v=2.0, path=path)
    assert abs(delta) <= max_s + 1e-12
    assert delta > 0.0
