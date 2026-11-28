"""Stanley front-axle path-tracking controller and Pure Pursuit comparison."""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import List, Optional, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from transforms import angle_wrap  # noqa: E402
from vehicle_models import bicycle_model  # noqa: E402


class StanleyController:
    """Nonlinear front-axle Stanley steering controller."""

    def __init__(
        self,
        wheelbase: float = 2.0,
        k_gain: float = 1.6,
        k_soft: float = 0.5,
        max_steer: float = math.radians(35.0),
    ) -> None:
        self.wheelbase = float(wheelbase)
        self.k_gain = float(k_gain)
        self.k_soft = float(k_soft)
        self.max_steer = float(max_steer)

    def compute_steering(
        self,
        x: float,
        y: float,
        theta: float,
        v: float,
        path_xy: np.ndarray,
        path_yaw: np.ndarray,
        min_idx: int = 0,
    ) -> Tuple[float, int, float]:
        """Compute steering delta (rad), nearest index, and signed front-axle CTE."""
        fx = x + self.wheelbase * math.cos(theta)
        fy = y + self.wheelbase * math.sin(theta)

        diffs = path_xy[min_idx:] - np.array([fx, fy])
        dists_sq = np.sum(diffs * diffs, axis=1)
        nearest_idx = min_idx + int(np.argmin(dists_sq))

        tx, ty = path_xy[nearest_idx]
        yaw_ref = float(path_yaw[nearest_idx])

        heading_err = angle_wrap(yaw_ref - theta)
        # Positive when front axle is to the right of path -> steer left (+delta)
        dx = fx - tx
        dy = fy - ty
        cte_signed = math.sin(yaw_ref) * dx - math.cos(yaw_ref) * dy

        crosstrack_steer = math.atan2(self.k_gain * cte_signed, abs(v) + self.k_soft)
        delta = angle_wrap(heading_err + crosstrack_steer)
        delta = max(-self.max_steer, min(self.max_steer, delta))
        return delta, nearest_idx, cte_signed


def build_reference_path() -> Tuple[np.ndarray, np.ndarray]:
    """Build smooth S-curve waypoints and tangent yaws."""
    xs = np.linspace(0.0, 40.0, 200)
    ys = 4.0 * np.sin(0.18 * xs) + 0.05 * xs
    path_xy = np.column_stack([xs, ys])
    dx = np.gradient(xs)
    dy = np.gradient(ys)
    path_yaw = np.arctan2(dy, dx)
    return path_xy, path_yaw


def simulate_stanley(
    init_pose: Tuple[float, float, float] = (0.0, -2.5, 0.2),
    v: float = 4.0,
    dt: float = 0.05,
    max_steps: int = 300,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Simulate Stanley controller tracking the S-curve reference path."""
    path_xy, path_yaw = build_reference_path()
    ctrl = StanleyController(wheelbase=2.0, k_gain=1.6, k_soft=0.5)

    x, y, theta = init_pose
    traj: List[Tuple[float, float, float]] = []
    errors: List[float] = []
    min_idx = 0

    for _ in range(max_steps):
        traj.append((x, y, theta))
        if math.hypot(path_xy[-1, 0] - x, path_xy[-1, 1] - y) < 1.0:
            errors.append(0.0)
            break

        delta, nearest_idx, cte = ctrl.compute_steering(
            x, y, theta, v, path_xy, path_yaw, min_idx=min_idx
        )
        min_idx = max(min_idx, nearest_idx)
        errors.append(abs(cte))
        x, y, theta = bicycle_model(x, y, theta, v, delta, ctrl.wheelbase, dt)

    return path_xy, np.array(traj), np.array(errors)


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate Stanley tracking alongside Pure Pursuit error comparison."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "pure_pursuit" / "python"))
    from pure_pursuit import simulate_pure_pursuit

    path_xy, traj_st, err_st = simulate_stanley()
    _, traj_pp, _, err_pp = simulate_pure_pursuit()

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.5, 6.8))
    ax1.plot(path_xy[:, 0], path_xy[:, 1], "k--", lw=1.5, label="Reference path")
    (st_line,) = ax1.plot([], [], "g-", lw=2.2, label="Stanley")
    (pp_line,) = ax1.plot([], [], "b:", lw=2.0, label="Pure Pursuit")
    ax1.set_xlim(-2, 42)
    ax1.set_ylim(-5, 8)
    ax1.set_aspect("equal")
    ax1.grid(True, alpha=0.3)
    ax1.set_title("Stanley vs Pure Pursuit Path Tracking")
    ax1.legend(loc="upper left", fontsize=8.5)

    ax2.set_title("Cross-Track Error Comparison")
    ax2.set_xlabel("Step")
    ax2.set_ylabel("|CTE| (m)")
    ax2.grid(True, alpha=0.3)
    max_len = max(len(err_st), len(err_pp))
    ax2.set_xlim(0, max_len)
    ax2.set_ylim(0, max(float(np.max(err_st)), float(np.max(err_pp))) * 1.1)
    (err_st_line,) = ax2.plot([], [], "g-", lw=1.8, label="Stanley |CTE|")
    (err_pp_line,) = ax2.plot([], [], "b:", lw=1.8, label="Pure Pursuit |CTE|")
    ax2.legend(loc="upper right", fontsize=8.5)

    stride = max(1, max_len // 60)
    frames = list(range(1, max_len + 1, stride))

    def update(n: int):
        n_st = min(n, len(traj_st))
        n_pp = min(n, len(traj_pp))
        st_line.set_data(traj_st[:n_st, 0], traj_st[:n_st, 1])
        pp_line.set_data(traj_pp[:n_pp, 0], traj_pp[:n_pp, 1])
        err_st_line.set_data(np.arange(n_st), err_st[:n_st])
        err_pp_line.set_data(np.arange(n_pp), err_pp[:n_pp])
        return st_line, pp_line, err_st_line, err_pp_line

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

    parser = argparse.ArgumentParser(description="Stanley Path Tracking Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    _, traj, errs = simulate_stanley()
    print(f"Stanley: steps={len(traj)}, initial_cte={errs[0]:.3f} m, mean_cte={np.mean(errs):.3f} m")
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
