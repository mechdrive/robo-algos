"""Unit tests for Dijkstra grid path planner."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from dijkstra import build_demo_map, dijkstra  # noqa: E402
from grid_map import GridMap  # noqa: E402


def test_dijkstra_empty_grid_shortest_cost() -> None:
    """Straight diagonal path on a free 5x5 grid has cost 4*sqrt(2)."""
    gm = GridMap(5, 5, resolution=1.0)
    path, cost, _ = dijkstra(gm, (0, 0), (4, 4), allow_diagonal=True)
    assert path[0] == (0, 0)
    assert path[-1] == (4, 4)
    assert math.isclose(cost, 4.0 * math.sqrt(2.0), rel_tol=1e-9)


def test_dijkstra_avoids_obstacles() -> None:
    """Generated path never passes through any occupied cell."""
    gm, start, goal = build_demo_map()
    path, cost, explored = dijkstra(gm, start, goal, allow_diagonal=True)
    assert len(path) > 0
    assert math.isfinite(cost)
    assert len(explored) > 0
    for gx, gy in path:
        assert gm.is_free(gx, gy)


def test_dijkstra_blocked_goal_returns_no_path() -> None:
    """Completely walled-off goal returns empty path and infinite cost."""
    gm = GridMap(6, 6, resolution=1.0)
    gm.add_rectangular_obstacle(3, 0, 3, 5)
    path, cost, _ = dijkstra(gm, (0, 0), (5, 5), allow_diagonal=True)
    assert path == []
    assert math.isinf(cost)


def test_dijkstra_cardinal_only() -> None:
    """With diagonals disabled, Manhattan distance cost is exact."""
    gm = GridMap(5, 5, resolution=0.5)
    path, cost, _ = dijkstra(gm, (0, 0), (3, 4), allow_diagonal=False)
    assert len(path) == 8
    assert math.isclose(cost, 7.0 * 0.5, rel_tol=1e-9)
