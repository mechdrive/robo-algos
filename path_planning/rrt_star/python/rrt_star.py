"""RRT* (Optimal RRT) 2D planner with rewiring and cost-vs-iteration tracking."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

CircleObstacle = Tuple[float, float, float]
Point2D = Tuple[float, float]


@dataclass
class RRTStarNode:
    x: float
    y: float
    parent: Optional[int] = None
    cost: float = 0.0


def segment_free(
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
            d2 = (p1[0] - ox) ** 2 + (p1[1] - oy) ** 2
        else:
            t = max(0.0, min(1.0, ((ox - p1[0]) * dx + (oy - p1[1]) * dy) / seg_len_sq))
            px = p1[0] + t * dx
            py = p1[1] + t * dy
            d2 = (px - ox) ** 2 + (py - oy) ** 2
        if d2 <= eff_r * eff_r:
            return False
    return True


def _propagate_cost(nodes: List[RRTStarNode], root_idx: int) -> None:
    """Propagate updated costs down the subtree rooted at root_idx."""
    children: List[List[int]] = [[] for _ in nodes]
    for idx, nd in enumerate(nodes):
        if nd.parent is not None:
            children[nd.parent].append(idx)
    stack = [root_idx]
    while stack:
        cur = stack.pop()
        for ch in children[cur]:
            step = math.hypot(nodes[ch].x - nodes[cur].x, nodes[ch].y - nodes[cur].y)
            nodes[ch].cost = nodes[cur].cost + step
            stack.append(ch)


def rrt_star_plan(
    start: Point2D,
    goal: Point2D,
    obstacles: Sequence[CircleObstacle],
    bounds: Tuple[float, float, float, float] = (0.0, 12.0, 0.0, 12.0),
    step_size: float = 0.8,
    rewire_radius: float = 2.0,
    goal_sample_rate: float = 0.1,
    max_iter: int = 450,
    seed: int = 42,
    clearance: float = 0.2,
) -> Tuple[List[Point2D], float, List[Tuple[int, float]], List[RRTStarNode]]:
    """Run 2D RRT* planning from start to goal.

    Returns:
        (best_path, best_cost, cost_history[(iter, best_cost)], nodes)
    """
    rng = np.random.default_rng(seed)
    nodes: List[RRTStarNode] = [RRTStarNode(start[0], start[1], None, 0.0)]
    xmin, xmax, ymin, ymax = bounds

    if not segment_free(start, start, obstacles, clearance) or not segment_free(
        goal, goal, obstacles, clearance
    ):
        return [], float("inf"), [], nodes

    best_goal_idx: Optional[int] = None
    best_cost = float("inf")
    cost_history: List[Tuple[int, float]] = []

    for it in range(1, max_iter + 1):
        if rng.random() < goal_sample_rate:
            rx, ry = goal
        else:
            rx = float(rng.uniform(xmin, xmax))
            ry = float(rng.uniform(ymin, ymax))

        nearest_idx = min(
            range(len(nodes)),
            key=lambda i: (nodes[i].x - rx) ** 2 + (nodes[i].y - ry) ** 2,
        )
        nearest = nodes[nearest_idx]
        dist = math.hypot(rx - nearest.x, ry - nearest.y)
        if dist < 1e-9:
            continue

        scale = min(step_size, dist) / dist
        nx = nearest.x + scale * (rx - nearest.x)
        ny = nearest.y + scale * (ry - nearest.y)
        if not (xmin <= nx <= xmax and ymin <= ny <= ymax):
            continue
        if not segment_free((nearest.x, nearest.y), (nx, ny), obstacles, clearance):
            continue

        # Neighborhood selection
        r_n = min(rewire_radius, max(step_size * 1.2, 6.0 * math.sqrt(math.log(len(nodes) + 1.0) / (len(nodes) + 1.0))))
        near_indices = [
            i
            for i, nd in enumerate(nodes)
            if math.hypot(nd.x - nx, nd.y - ny) <= r_n
        ]

        best_parent = nearest_idx
        min_cost = nearest.cost + math.hypot(nx - nearest.x, ny - nearest.y)
        for i in near_indices:
            cand_cost = nodes[i].cost + math.hypot(nx - nodes[i].x, ny - nodes[i].y)
            if cand_cost < min_cost and segment_free(
                (nodes[i].x, nodes[i].y), (nx, ny), obstacles, clearance
            ):
                min_cost = cand_cost
                best_parent = i

        new_idx = len(nodes)
        nodes.append(RRTStarNode(nx, ny, best_parent, min_cost))

        # Rewire nearby nodes through new_idx
        for i in near_indices:
            if i == best_parent:
                continue
            new_via = min_cost + math.hypot(nodes[i].x - nx, nodes[i].y - ny)
            if new_via + 1e-9 < nodes[i].cost and segment_free(
                (nx, ny), (nodes[i].x, nodes[i].y), obstacles, clearance
            ):
                nodes[i].parent = new_idx
                nodes[i].cost = new_via
                _propagate_cost(nodes, i)

        # Connect to goal if close
        d_goal = math.hypot(goal[0] - nx, goal[1] - ny)
        if d_goal <= step_size * 1.5 and segment_free((nx, ny), goal, obstacles, clearance):
            total_goal_cost = min_cost + d_goal
            if total_goal_cost < best_cost:
                if best_goal_idx is None:
                    best_goal_idx = len(nodes)
                    nodes.append(RRTStarNode(goal[0], goal[1], new_idx, total_goal_cost))
                else:
                    nodes[best_goal_idx].parent = new_idx
                    nodes[best_goal_idx].cost = total_goal_cost
                best_cost = total_goal_cost

        if best_goal_idx is not None:
            best_cost = nodes[best_goal_idx].cost
            cost_history.append((it, best_cost))

    if best_goal_idx is None:
        return [], float("inf"), cost_history, nodes

    path: List[Point2D] = []
    cur: Optional[int] = best_goal_idx
    while cur is not None:
        path.append((nodes[cur].x, nodes[cur].y))
        cur = nodes[cur].parent
    path.reverse()
    return path, best_cost, cost_history, nodes


def demo_scene() -> Tuple[Point2D, Point2D, List[CircleObstacle]]:
    """Deterministic obstacle field for RRT*."""
    obstacles: List[CircleObstacle] = [
        (4.0, 4.0, 1.3),
        (4.5, 8.0, 1.2),
        (7.5, 5.5, 1.4),
        (8.0, 9.0, 1.0),
        (6.0, 2.0, 0.9),
    ]
    return (1.0, 1.0), (10.5, 10.5), obstacles


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate RRT* tree + path alongside cost-vs-iteration convergence."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.collections import LineCollection
    from matplotlib.patches import Circle
    import matplotlib.pyplot as plt

    start, goal, obstacles = demo_scene()
    path, best_cost, history, nodes = rrt_star_plan(start, goal, obstacles, max_iter=450, seed=42)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 5.2))
    ax1.set_xlim(0, 12)
    ax1.set_ylim(0, 12)
    ax1.set_aspect("equal")
    ax1.grid(True, alpha=0.3)
    ax1.set_title(f"RRT* Tree & Rewired Path (cost={best_cost:.2f})")
    for ox, oy, r in obstacles:
        ax1.add_patch(Circle((ox, oy), r, color="slategray", alpha=0.85))
    ax1.plot(start[0], start[1], "go", markersize=9, label="Start")
    ax1.plot(goal[0], goal[1], "r*", markersize=12, label="Goal")
    lc = LineCollection([], colors="teal", linewidths=0.9, alpha=0.65)
    ax1.add_collection(lc)
    (path_line,) = ax1.plot([], [], "-", color="crimson", lw=2.5, label="Best Path")
    ax1.legend(loc="upper left", fontsize=8)

    ax2.set_title("Path Cost vs Iteration")
    ax2.set_xlabel("Iteration")
    ax2.set_ylabel("Path Cost (m)")
    ax2.grid(True, alpha=0.3)
    if history:
        iters = [h[0] for h in history]
        costs = [h[1] for h in history]
        ax2.set_xlim(0, max(iters) + 10)
        ax2.set_ylim(min(costs) * 0.9, max(costs) * 1.08)
    else:
        iters, costs = [], []
    (cost_line,) = ax2.plot([], [], "-", color="royalblue", lw=2.0)

    edges = [
        [(nodes[nd.parent].x, nodes[nd.parent].y), (nd.x, nd.y)]
        for nd in nodes
        if nd.parent is not None
    ]
    n_frames = 50
    frame_ids = list(range(1, n_frames + 1)) + [n_frames] * 10

    def update(f: int):
        frac = f / n_frames
        k_edges = int(frac * len(edges))
        lc.set_segments(edges[:k_edges])
        k_hist = int(frac * len(iters))
        cost_line.set_data(iters[:k_hist], costs[:k_hist])
        if f >= n_frames and path:
            parr = np.array(path)
            path_line.set_data(parr[:, 0], parr[:, 1])
        else:
            path_line.set_data([], [])
        return lc, path_line, cost_line

    anim = FuncAnimation(fig, update, frames=frame_ids, interval=60, blit=True)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=18))
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="RRT* 2D Planner Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    s, g, obs = demo_scene()
    path, cost, hist, tree = rrt_star_plan(s, g, obs, seed=42)
    print(f"RRT*: path_len={len(path)}, cost={cost:.4f}, nodes={len(tree)}, updates={len(hist)}")
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
