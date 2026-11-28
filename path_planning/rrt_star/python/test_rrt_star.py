"""Unit tests for RRT* 2D planner."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))

from rrt_star import demo_scene, rrt_star_plan, segment_free  # noqa: E402


def test_rrt_star_finds_valid_path() -> None:
    """RRT* finds a collision-free path on the benchmark scene."""
    start, goal, obstacles = demo_scene()
    path, cost, hist, _ = rrt_star_plan(start, goal, obstacles, max_iter=450, seed=42)
    assert len(path) >= 2
    assert math.isfinite(cost)
    assert len(hist) > 0
    for p1, p2 in zip(path[:-1], path[1:]):
        assert segment_free(p1, p2, obstacles, clearance=0.2)


def test_rrt_star_cost_non_increasing() -> None:
    """Best goal path cost is monotonically non-increasing across iterations."""
    start, goal, obstacles = demo_scene()
    _, _, hist, _ = rrt_star_plan(start, goal, obstacles, max_iter=500, seed=42)
    assert len(hist) >= 2
    costs = [c for _, c in hist]
    for prev, nxt in zip(costs[:-1], costs[1:]):
        assert nxt <= prev + 1e-9
    assert costs[-1] <= costs[0] + 1e-9


def test_rrt_star_empty_space_approaches_straight_line() -> None:
    """In an obstacle-free space, RRT* path cost approaches Euclidean distance."""
    start, goal = (1.0, 1.0), (9.0, 7.0)
    straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
    _, cost, _, _ = rrt_star_plan(start, goal, [], max_iter=500, seed=42)
    assert cost < straight * 1.15
