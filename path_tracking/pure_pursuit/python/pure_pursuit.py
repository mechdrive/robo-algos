"""Pure Pursuit geometric path-tracking controller for a kinematic bicycle."""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import List, Optional, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from transforms import angle_wrap  # noqa: E402
from vehicle_models import bicycle_model  # noqa: E402


class PurePursuitController:
    """Geometric Pure Pursuit steering controller (rear-axle reference)."""

    def __init__(
        self,
        wheelbase: float = 2.0,
        lookahead_base: float = 1.5,
        lookahead_gain: float = 0.3,
        max_steer: float = math.radians(35.0),
    ) -> None:
        self.wheelbase = float(wheelbase)
        self.lookahead_base = float(lookahead_base)
        self.lookahead_gain = float(lookahead_gain)
        self.max_steer = float(max_steer)

    def find_lookahead_point(
        self,
        x: float,
        y: float,
        path: np.ndarray,
        lookahead: float,
        min_idx: int = 0,
    ) -> Tuple[int, np.ndarray]:
        """Find nearest forward index and first waypoint at distance >= lookahead."""
        dists = np.linalg.norm(path[min_idx:] - np.array([x, y]), axis=1)
        nearest_idx = min_idx + int(np.argmin(dists))

        target_idx = nearest_idx
        while target_idx < len(path) - 1:
            d = float(np.hypot(path[target_idx, 0] - x, path[target_idx, 1] - y))
            if d >= lookahead:
                break
            target_idx += 1
        return target_idx, path[target_idx]

    def compute_steering(
        self,
        x: float,
        y: float,
        theta: float,
        v: float,
        path: np.ndarray,
        min_idx: int = 0,
    ) -> Tuple[float, int, np.ndarray]:
        """Compute steering angle delta (rad) and selected lookahead target."""
        ld = max(0.2, self.lookahead_base + self.lookahead_gain * abs(v))
        target_idx, target = self.find_lookahead_point(x, y, path, ld, min_idx=min_idx)

        alpha = angle_wrap(math.atan2(target[1] - y, target[0] - x) - theta)
        actual_ld = max(0.2, math.hypot(target[0] - x, target[1] - y))
        delta = math.atan2(2.0 * self.wheelbase * math.sin(alpha), actual_ld)
        delta = max(-self.max_steer, min(self.max_steer, delta))
        return delta, target_idx, target


def build_reference_path() -> np.ndarray:
    """Create a smooth S-curve reference trajectory in meters."""
    xs = np.linspace(0.0, 40.0, 200)
    ys = 4.0 * np.sin(0.18 * xs) + 0.05 * xs
    return np.column_stack([xs, ys])


def simulate_pure_pursuit(
    init_pose: Tuple[float, float, float] = (0.0, -2.5, 0.2),
    v: float = 4.0,
    dt: float = 0.05,
    max_steps: int = 300,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Simulate Pure Pursuit tracking an S-curve reference path."""
    path = build_reference_path()
    ctrl = PurePursuitController(wheelbase=2.0, lookahead_base=1.8, lookahead_gain=0.35)

    x, y, theta = init_pose
    traj: List[Tuple[float, float, float]] = []
    targets: List[np.ndarray] = []
    errors: List[float] = []
    min_idx = 0

    for _ in range(max_steps):
        traj.append((x, y, theta))
        cte = float(np.min(np.linalg.norm(path - np.array([x, y]), axis=1)))
        errors.append(cte)

        if math.hypot(path[-1, 0] - x, path[-1, 1] - y) < 1.0:
            targets.append(path[-1])
            break

        delta, target_idx, target = ctrl.compute_steering(x, y, theta, v, path, min_idx=min_idx)
        min_idx = max(min_idx, target_idx - 5)
        targets.append(target)
        x, y, theta = bicycle_model(x, y, theta, v, delta, ctrl.wheelbase, dt)

    return path, np.array(traj), np.array(targets), np.array(errors)


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate Pure Pursuit vehicle tracking and lookahead target."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    path, traj, targets, _ = simulate_pure_pursuit()
    fig, ax = plt.subplots(figsize=(8.5, 4.8))
    ax.plot(path[:, 0], path[:, 1], "k--", lw=1.5, label="Reference path")
    (veh_line,) = ax.plot([], [], "b-", lw=2.0, label="Pure Pursuit trajectory")
    (veh_dot,) = ax.plot([], [], "bo", markersize=7)
    (look_dot,) = ax.plot([], [], "r*", markersize=10, label="Lookahead target")
    ax.set_xlim(-2, 42)
    ax.set_ylim(-6, 9)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("Pure Pursuit Path Tracking (wheelbase=2.0 m)")
    ax.legend(loc="upper left", fontsize=8.5)

    stride = max(1, len(traj) // 65)
    frames = list(range(1, len(traj) + 1, stride))

    def update(n: int):
        i = n - 1
        veh_line.set_data(traj[:n, 0], traj[:n, 1])
        veh_dot.set_data([traj[i, 0]], [traj[i, 1]])
        look_dot.set_data([targets[i, 0]], [targets[i, 1]])
        return veh_line, veh_dot, look_dot

    anim = FuncAnimation(fig, update, frames=frames, interval=55, blit=True)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=18))
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Pure Pursuit Path Tracking Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    _, traj, _, errs = simulate_pure_pursuit()
    print(f"Pure Pursuit: steps={len(traj)}, initial_cte={errs[0]:.3f} m, final_cte={errs[-1]:.3f} m")
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
