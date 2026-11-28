"""Unit tests for RRT 2D planner."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))

from rrt import demo_scene, rrt_plan, segment_circle_free  # noqa: E402


def test_rrt_finds_collision_free_path() -> None:
    """RRT finds a valid obstacle-free path on the deterministic demo scene."""
    start, goal, obstacles = demo_scene()
    path, tree = rrt_plan(start, goal, obstacles, seed=42)
    assert len(path) >= 2
    assert path[0] == start
    assert path[-1] == goal
    assert len(tree) >= len(path)
    for p1, p2 in zip(path[:-1], path[1:]):
        assert segment_circle_free(p1, p2, obstacles, clearance=0.2)


def test_rrt_reproducible_with_seed() -> None:
    """Same seed produces identical path and tree."""
    start, goal, obstacles = demo_scene()
    p1, t1 = rrt_plan(start, goal, obstacles, seed=7)
    p2, t2 = rrt_plan(start, goal, obstacles, seed=7)
    assert p1 == p2
    assert len(t1) == len(t2)


def test_rrt_blocked_start_fails_gracefully() -> None:
    """Start inside an obstacle returns an empty path."""
    path, _ = rrt_plan((4.0, 4.0), (10.0, 10.0), [(4.0, 4.0, 1.0)], seed=42)
    assert path == []
