"""Rapidly-exploring Random Tree (RRT) 2D planner with fixed-seed reproducibility."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

CircleObstacle = Tuple[float, float, float]  # (cx, cy, radius)
Point2D = Tuple[float, float]


@dataclass
class RRTNode:
    x: float
    y: float
    parent: Optional[int] = None


def segment_circle_free(
    p1: Point2D,
    p2: Point2D,
    obstacles: Sequence[CircleObstacle],
    clearance: float = 0.2,
) -> bool:
    """Return True if segment p1->p2 clears every circular obstacle."""
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    seg_len_sq = dx * dx + dy * dy

    for ox, oy, r in obstacles:
        eff_r = r + clearance
        if seg_len_sq < 1e-12:
            dist_sq = (p1[0] - ox) ** 2 + (p1[1] - oy) ** 2
        else:
            t = ((ox - p1[0]) * dx + (oy - p1[1]) * dy) / seg_len_sq
            t = max(0.0, min(1.0, t))
            proj_x = p1[0] + t * dx
            proj_y = p1[1] + t * dy
            dist_sq = (proj_x - ox) ** 2 + (proj_y - oy) ** 2
        if dist_sq <= eff_r * eff_r:
            return False
    return True


def rrt_plan(
    start: Point2D,
    goal: Point2D,
    obstacles: Sequence[CircleObstacle],
    bounds: Tuple[float, float, float, float] = (0.0, 12.0, 0.0, 12.0),
    step_size: float = 0.6,
    goal_sample_rate: float = 0.1,
    max_iter: int = 1500,
    seed: int = 42,
    clearance: float = 0.2,
) -> Tuple[List[Point2D], List[RRTNode]]:
    """Run 2D RRT planning from start to goal.

    Returns:
        (path, tree_nodes). Path is empty if max_iter is reached without connection.
    """
    rng = np.random.default_rng(seed)
    nodes: List[RRTNode] = [RRTNode(start[0], start[1], None)]
    xmin, xmax, ymin, ymax = bounds

    if not segment_circle_free(start, start, obstacles, clearance) or not segment_circle_free(
        goal, goal, obstacles, clearance
    ):
        return [], nodes

    for _ in range(max_iter):
        if rng.random() < goal_sample_rate:
            rx, ry = goal
        else:
            rx = float(rng.uniform(xmin, xmax))
            ry = float(rng.uniform(ymin, ymax))

        # Nearest node in tree
        best_idx = 0
        best_d2 = float("inf")
        for idx, nd in enumerate(nodes):
            d2 = (nd.x - rx) ** 2 + (nd.y - ry) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = idx

        nearest = nodes[best_idx]
        dist = math.sqrt(best_d2)
        if dist < 1e-9:
            continue

        scale = min(step_size, dist) / dist
        nx = nearest.x + scale * (rx - nearest.x)
        ny = nearest.y + scale * (ry - nearest.y)

        if not (xmin <= nx <= xmax and ymin <= ny <= ymax):
            continue
        if not segment_circle_free((nearest.x, nearest.y), (nx, ny), obstacles, clearance):
            continue

        new_idx = len(nodes)
        nodes.append(RRTNode(nx, ny, best_idx))

        # Check direct connection to goal
        if math.hypot(goal[0] - nx, goal[1] - ny) <= step_size:
            if segment_circle_free((nx, ny), goal, obstacles, clearance):
                goal_idx = len(nodes)
                nodes.append(RRTNode(goal[0], goal[1], new_idx))
                path: List[Point2D] = []
                cur: Optional[int] = goal_idx
                while cur is not None:
                    path.append((nodes[cur].x, nodes[cur].y))
                    cur = nodes[cur].parent
                path.reverse()
                return path, nodes

    return [], nodes


def demo_scene() -> Tuple[Point2D, Point2D, List[CircleObstacle]]:
    """Deterministic benchmark obstacle field."""
    obstacles: List[CircleObstacle] = [
        (4.0, 4.0, 1.3),
        (4.5, 8.0, 1.2),
        (7.5, 5.5, 1.4),
        (8.0, 9.0, 1.0),
        (6.0, 2.0, 0.9),
    ]
    return (1.0, 1.0), (10.5, 10.5), obstacles


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate RRT tree expansion and final path."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.collections import LineCollection
    from matplotlib.patches import Circle
    import matplotlib.pyplot as plt

    start, goal, obstacles = demo_scene()
    path, nodes = rrt_plan(start, goal, obstacles, seed=42)

    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 12)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("RRT Tree Expansion (seed=42)")

    for ox, oy, r in obstacles:
        ax.add_patch(Circle((ox, oy), r, color="slategray", alpha=0.85))
    ax.plot(start[0], start[1], "go", markersize=9, label="Start")
    ax.plot(goal[0], goal[1], "r*", markersize=12, label="Goal")

    lc = LineCollection([], colors="steelblue", linewidths=1.0, alpha=0.75)
    ax.add_collection(lc)
    (path_line,) = ax.plot([], [], "-", color="crimson", lw=2.5, label="RRT Path")
    ax.legend(loc="upper left", fontsize=8)

    edges = [
        [(nodes[nd.parent].x, nodes[nd.parent].y), (nd.x, nd.y)]
        for nd in nodes
        if nd.parent is not None
    ]
    stride = max(1, len(edges) // 55)
    frames = list(range(0, len(edges) + 1, stride))
    if frames[-1] != len(edges):
        frames.append(len(edges))
    frames.extend([len(edges)] * 12)

    def update(n_edges: int):
        lc.set_segments(edges[:n_edges])
        if n_edges >= len(edges) and path:
            parr = np.array(path)
            path_line.set_data(parr[:, 0], parr[:, 1])
        else:
            path_line.set_data([], [])
        return lc, path_line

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

    parser = argparse.ArgumentParser(description="RRT 2D Planner Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    s, g, obs = demo_scene()
    path, tree = rrt_plan(s, g, obs, seed=42)
    print(f"RRT: path_points={len(path)}, tree_nodes={len(tree)}")
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
