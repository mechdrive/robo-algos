"""Dijkstra's shortest-path planner on a 2D occupancy grid."""

from __future__ import annotations

import heapq
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from grid_map import GridMap  # noqa: E402

Cell = Tuple[int, int]


def dijkstra(
    grid_map: GridMap,
    start: Cell,
    goal: Cell,
    allow_diagonal: bool = True,
) -> Tuple[List[Cell], float, List[Cell]]:
    """Find the shortest path on a GridMap using Dijkstra's algorithm.

    See THEORY.md for optimality proof and complexity analysis.

    Returns:
        (path, total_cost, explored_order)
        Returns ([], float('inf'), explored_order) if no path exists.
    """
    if not grid_map.is_free(*start) or not grid_map.is_free(*goal):
        return [], float("inf"), []

    dist: Dict[Cell, float] = {start: 0.0}
    parent: Dict[Cell, Cell] = {}
    closed: set[Cell] = set()
    explored: List[Cell] = []
    heap: List[Tuple[float, Cell]] = [(0.0, start)]

    while heap:
        cost, current = heapq.heappop(heap)
        if current in closed:
            continue
        closed.add(current)
        explored.append(current)

        if current == goal:
            path: List[Cell] = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            path.reverse()
            return path, cost, explored

        for nx, ny, step_cost in grid_map.neighbors(
            current[0], current[1], allow_diagonal=allow_diagonal
        ):
            nxt = (nx, ny)
            if nxt in closed:
                continue
            new_cost = cost + step_cost
            if new_cost < dist.get(nxt, float("inf")):
                dist[nxt] = new_cost
                parent[nxt] = current
                heapq.heappush(heap, (new_cost, nxt))

    return [], float("inf"), explored


def build_demo_map() -> Tuple[GridMap, Cell, Cell]:
    """Build a deterministic 20x20 grid map with barriers for demos and tests."""
    gm = GridMap(20, 20, resolution=1.0)
    gm.add_rectangular_obstacle(5, 0, 5, 13)
    gm.add_rectangular_obstacle(10, 6, 10, 19)
    gm.add_rectangular_obstacle(14, 0, 14, 11)
    return gm, (1, 1), (18, 17)


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate Dijkstra node expansion and final shortest path."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    gm, start, goal = build_demo_map()
    path, cost, explored = dijkstra(gm, start, goal, allow_diagonal=True)

    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    ax.imshow(gm.grid, cmap="Greys", origin="lower", vmin=0, vmax=1.5)
    ax.plot(start[0], start[1], "go", markersize=10, label="Start")
    ax.plot(goal[0], goal[1], "r*", markersize=12, label="Goal")
    (exp_pts,) = ax.plot([], [], "s", color="skyblue", markersize=5, alpha=0.65, label="Explored")
    (path_line,) = ax.plot([], [], "-", color="crimson", lw=2.5, label=f"Path (cost={cost:.2f})")
    ax.set_title("Dijkstra Shortest Path on 20x20 Occupancy Grid")
    ax.set_xlim(-0.5, gm.width - 0.5)
    ax.set_ylim(-0.5, gm.height - 0.5)
    ax.grid(True, alpha=0.25)
    ax.legend(loc="upper left", fontsize=8)

    stride = max(1, len(explored) // 60)
    frames = list(range(0, len(explored) + 1, stride))
    if frames[-1] != len(explored):
        frames.append(len(explored))
    frames.extend([len(explored)] * 12)

    def update(n_exp: int):
        pts = np.array(explored[:n_exp]) if n_exp > 0 else np.empty((0, 2))
        exp_pts.set_data(pts[:, 0] if len(pts) else [], pts[:, 1] if len(pts) else [])
        if n_exp >= len(explored) and path:
            parr = np.array(path)
            path_line.set_data(parr[:, 0], parr[:, 1])
        else:
            path_line.set_data([], [])
        return exp_pts, path_line

    anim = FuncAnimation(fig, update, frames=frames, interval=50, blit=True)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=20))
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Dijkstra Grid Planner Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    gm, s, g = build_demo_map()
    path, cost, explored = dijkstra(gm, s, g)
    print(f"Dijkstra: path_len={len(path)}, cost={cost:.4f}, explored={len(explored)}")
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
