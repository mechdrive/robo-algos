"""Unit tests for A* grid planner and comparison against Dijkstra."""

import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "dijkstra" / "python"))

from astar import astar, build_demo_map  # noqa: E402
from dijkstra import dijkstra  # noqa: E402
from grid_map import GridMap  # noqa: E402


def test_astar_euclidean_matches_dijkstra_cost() -> None:
    """Admissible Euclidean A* returns the exact same path cost as Dijkstra."""
    gm, start, goal = build_demo_map()
    _, d_cost, d_exp = dijkstra(gm, start, goal, allow_diagonal=True)
    a_path, a_cost, a_exp = astar(gm, start, goal, heuristic="euclidean", allow_diagonal=True)
    assert len(a_path) > 0
    assert math.isclose(a_cost, d_cost, rel_tol=1e-9)
    assert len(a_exp) <= len(d_exp)


def test_astar_manhattan_4way_optimal() -> None:
    """Manhattan heuristic is optimal on 4-connected grids."""
    gm, start, goal = build_demo_map()
    _, d_cost, _ = dijkstra(gm, start, goal, allow_diagonal=False)
    a_path, a_cost, _ = astar(gm, start, goal, heuristic="manhattan", allow_diagonal=False)
    assert len(a_path) > 0
    assert math.isclose(a_cost, d_cost, rel_tol=1e-9)


def test_astar_never_hits_obstacles() -> None:
    """Every cell in the returned path is free."""
    gm, start, goal = build_demo_map()
    path, _, _ = astar(gm, start, goal, heuristic="euclidean")
    assert all(gm.is_free(gx, gy) for gx, gy in path)


def test_astar_unreachable_and_invalid_heuristic() -> None:
    """Blocked goal yields empty path; unknown heuristic raises ValueError."""
    gm = GridMap(6, 6, resolution=1.0)
    gm.add_rectangular_obstacle(2, 0, 2, 5)
    path, cost, _ = astar(gm, (0, 0), (5, 5))
    assert path == []
    assert math.isinf(cost)

    with pytest.raises(ValueError, match="Unknown heuristic"):
        astar(gm, (0, 0), (1, 1), heuristic="chebyshev")  # type: ignore[arg-type]
