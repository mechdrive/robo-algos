"""Unit tests for Stanley path-tracking controller."""

import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from stanley import StanleyController, simulate_stanley  # noqa: E402


def test_stanley_cte_decreases() -> None:
    """Stanley reduces initial cross-track offset to near zero."""
    _, traj, errs = simulate_stanley(init_pose=(0.0, -2.5, 0.0))
    assert errs[-1] < errs[0]
    assert float(np.mean(errs[len(errs) // 2 :])) < 0.35
    assert len(traj) > 10


def test_stanley_aligned_gives_zero_steer() -> None:
    """Front axle aligned on straight path commands zero steering."""
    xs = np.linspace(0.0, 20.0, 40)
    path_xy = np.column_stack([xs, np.zeros_like(xs)])
    path_yaw = np.zeros_like(xs)
    ctrl = StanleyController(wheelbase=2.0)
    delta, _, cte = ctrl.compute_steering(0.0, 0.0, 0.0, 3.0, path_xy, path_yaw)
    assert abs(cte) < 1e-9
    assert abs(delta) < 1e-9


def test_stanley_steers_toward_path() -> None:
    """Vehicle positioned below x-axis path steers left (positive)."""
    xs = np.linspace(0.0, 20.0, 40)
    path_xy = np.column_stack([xs, np.zeros_like(xs)])
    path_yaw = np.zeros_like(xs)
    ctrl = StanleyController(wheelbase=2.0, max_steer=math.radians(35.0))
    delta, _, cte = ctrl.compute_steering(2.0, -1.5, 0.0, 3.0, path_xy, path_yaw)
    assert cte < 0.0 or delta > 0.0
    assert delta > 0.0
    assert abs(delta) <= math.radians(35.0) + 1e-12
