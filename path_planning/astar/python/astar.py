"""A* path planner on a 2D occupancy grid with Manhattan and Euclidean heuristics."""

from __future__ import annotations

import heapq
import math
from pathlib import Path
import sys
from typing import Callable, Dict, List, Literal, Optional, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from grid_map import GridMap  # noqa: E402

Cell = Tuple[int, int]
HeuristicName = Literal["euclidean", "manhattan"]


def euclidean_heuristic(a: Cell, b: Cell, resolution: float = 1.0) -> float:
    """Admissible L2 distance heuristic in meters."""
    return resolution * math.hypot(b[0] - a[0], b[1] - a[1])


def manhattan_heuristic(a: Cell, b: Cell, resolution: float = 1.0) -> float:
    """L1 Manhattan distance heuristic in meters (admissible for 4-way grids)."""
    return resolution * (abs(b[0] - a[0]) + abs(b[1] - a[1]))


def astar(
    grid_map: GridMap,
    start: Cell,
    goal: Cell,
    heuristic: HeuristicName = "euclidean",
    allow_diagonal: bool = True,
) -> Tuple[List[Cell], float, List[Cell]]:
    """Find a path on GridMap using A* search.

    See THEORY.md for admissibility, consistency, and complexity analysis.

    Returns:
        (path, total_cost, explored_order)
    """
    if not grid_map.is_free(*start) or not grid_map.is_free(*goal):
        return [], float("inf"), []

    h_fn: Callable[[Cell, Cell, float], float]
    if heuristic == "euclidean":
        h_fn = euclidean_heuristic
    elif heuristic == "manhattan":
        h_fn = manhattan_heuristic
    else:
        raise ValueError(f"Unknown heuristic '{heuristic}'. Use 'euclidean' or 'manhattan'.")

    g_score: Dict[Cell, float] = {start: 0.0}
    parent: Dict[Cell, Cell] = {}
    closed: set[Cell] = set()
    explored: List[Cell] = []

    h0 = h_fn(start, goal, grid_map.resolution)
    heap: List[Tuple[float, float, Cell]] = [(h0, 0.0, start)]

    while heap:
        _, g_cur, current = heapq.heappop(heap)
        if current in closed:
            continue
        closed.add(current)
        explored.append(current)

        if current == goal:
            path: List[Cell] = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            path.reverse()
            return path, g_cur, explored

        for nx, ny, step_cost in grid_map.neighbors(
            current[0], current[1], allow_diagonal=allow_diagonal
        ):
            nxt = (nx, ny)
            if nxt in closed:
                continue
            tentative_g = g_cur + step_cost
            if tentative_g < g_score.get(nxt, float("inf")):
                g_score[nxt] = tentative_g
                parent[nxt] = current
                f_score = tentative_g + h_fn(nxt, goal, grid_map.resolution)
                heapq.heappush(heap, (f_score, tentative_g, nxt))

    return [], float("inf"), explored


def build_demo_map() -> Tuple[GridMap, Cell, Cell]:
    """Build the same 20x20 barrier map used by Dijkstra for direct comparison."""
    gm = GridMap(20, 20, resolution=1.0)
    gm.add_rectangular_obstacle(5, 0, 5, 13)
    gm.add_rectangular_obstacle(10, 6, 10, 19)
    gm.add_rectangular_obstacle(14, 0, 14, 11)
    return gm, (1, 1), (18, 17)


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate side-by-side Euclidean vs Manhattan A* exploration."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    gm, start, goal = build_demo_map()
    path_e, cost_e, exp_e = astar(gm, start, goal, heuristic="euclidean", allow_diagonal=True)
    path_m, cost_m, exp_m = astar(gm, start, goal, heuristic="manhattan", allow_diagonal=True)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 5.2))
    configs = [
        (ax1, "Euclidean A*", path_e, cost_e, exp_e, "royalblue"),
        (ax2, "Manhattan A*", path_m, cost_m, exp_m, "darkorange"),
    ]

    artists = []
    for ax, title, _, cost, exp, color in configs:
        ax.imshow(gm.grid, cmap="Greys", origin="lower", vmin=0, vmax=1.5)
        ax.plot(start[0], start[1], "go", markersize=9)
        ax.plot(goal[0], goal[1], "r*", markersize=11)
        (e_pts,) = ax.plot([], [], "s", color=color, markersize=5, alpha=0.55, label="Explored")
        (p_line,) = ax.plot([], [], "-", color="crimson", lw=2.5, label=f"Path (cost={cost:.2f})")
        ax.set_title(f"{title} ({len(exp)} expanded)")
        ax.set_xlim(-0.5, gm.width - 0.5)
        ax.set_ylim(-0.5, gm.height - 0.5)
        ax.grid(True, alpha=0.25)
        ax.legend(loc="upper left", fontsize=8)
        artists.append((e_pts, p_line))

    max_exp = max(len(exp_e), len(exp_m))
    stride = max(1, max_exp // 50)
    frames = list(range(0, max_exp + 1, stride))
    if frames[-1] != max_exp:
        frames.append(max_exp)
    frames.extend([max_exp] * 12)

    def update(n: int):
        changed = []
        for idx, (_, _, path, _, exp, _) in enumerate(configs):
            e_pts, p_line = artists[idx]
            k = min(n, len(exp))
            pts = np.array(exp[:k]) if k > 0 else np.empty((0, 2))
            e_pts.set_data(pts[:, 0] if len(pts) else [], pts[:, 1] if len(pts) else [])
            if k >= len(exp) and path:
                parr = np.array(path)
                p_line.set_data(parr[:, 0], parr[:, 1])
            else:
                p_line.set_data([], [])
            changed.extend([e_pts, p_line])
        return tuple(changed)

    anim = FuncAnimation(fig, update, frames=frames, interval=60, blit=True)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=18))
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="A* Grid Planner Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    gm, s, g = build_demo_map()
    for heur in ("euclidean", "manhattan"):
        p, c, ex = astar(gm, s, g, heuristic=heur)  # type: ignore[arg-type]
        print(f"A* ({heur:9s}): path_len={len(p)}, cost={c:.4f}, explored={len(ex)}")

    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
