"""Dynamic Window Approach (DWA) local obstacle-avoidance planner."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import List, Optional, Sequence, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from transforms import angle_wrap  # noqa: E402

Obstacle = Tuple[float, float]


@dataclass(frozen=True)
class DWAConfig:
    max_speed: float = 1.2
    min_speed: float = 0.0
    max_yaw_rate: float = math.radians(60.0)
    max_accel: float = 1.5
    max_dyaw_rate: float = math.radians(120.0)
    v_resolution: float = 0.1
    yaw_resolution: float = math.radians(5.0)
    dt: float = 0.1
    predict_time: float = 2.0
    robot_radius: float = 0.45
    to_goal_gain: float = 1.2
    speed_gain: float = 1.0
    obstacle_gain: float = 1.0


def motion_step(state: np.ndarray, v: float, omega: float, dt: float) -> np.ndarray:
    """Propagate state [x, y, theta, v, omega] by dt."""
    x, y, theta, _, _ = state
    theta_next = angle_wrap(float(theta) + omega * dt)
    x_next = float(x) + v * math.cos(float(theta)) * dt
    y_next = float(y) + v * math.sin(float(theta)) * dt
    return np.array([x_next, y_next, theta_next, v, omega], dtype=float)


def predict_trajectory(
    state: np.ndarray, v: float, omega: float, cfg: DWAConfig
) -> np.ndarray:
    """Simulate forward rollout for predict_time seconds."""
    n_steps = max(1, int(round(cfg.predict_time / cfg.dt)))
    traj = np.zeros((n_steps + 1, 5), dtype=float)
    cur = state.copy()
    traj[0] = cur
    for k in range(1, n_steps + 1):
        cur = motion_step(cur, v, omega, cfg.dt)
        traj[k] = cur
    return traj


def dwa_control(
    state: np.ndarray,
    goal: Tuple[float, float],
    obstacles: np.ndarray,
    cfg: DWAConfig = DWAConfig(),
) -> Tuple[float, float, np.ndarray]:
    """Select best (v, omega) within the dynamic window and return its rollout."""
    v_min = max(cfg.min_speed, float(state[3]) - cfg.max_accel * cfg.dt)
    v_max = min(cfg.max_speed, float(state[3]) + cfg.max_accel * cfg.dt)
    w_min = max(-cfg.max_yaw_rate, float(state[4]) - cfg.max_dyaw_rate * cfg.dt)
    w_max = min(cfg.max_yaw_rate, float(state[4]) + cfg.max_dyaw_rate * cfg.dt)

    v_samples = np.arange(v_min, v_max + 1e-9, cfg.v_resolution)
    w_samples = np.arange(w_min, w_max + 1e-9, cfg.yaw_resolution)

    best_score = -float("inf")
    best_u = (0.0, 0.0)
    best_traj = np.tile(state, (2, 1))

    for v in v_samples:
        for w in w_samples:
            traj = predict_trajectory(state, float(v), float(w), cfg)

            # Heading score (1 when pointed straight at goal, 0 when opposite)
            dx = goal[0] - traj[-1, 0]
            dy = goal[1] - traj[-1, 1]
            goal_angle = math.atan2(dy, dx)
            heading_err = abs(angle_wrap(goal_angle - float(traj[-1, 2])))
            heading_score = (math.pi - heading_err) / math.pi

            # Obstacle clearance
            if len(obstacles) > 0:
                diff = traj[:, :2, None] - obstacles.T[None, :, :]
                dists = np.hypot(diff[:, 0, :], diff[:, 1, :])
                min_dist = float(np.min(dists))
                if min_dist <= cfg.robot_radius:
                    continue
                obs_score = min(min_dist, 3.0) / 3.0
            else:
                obs_score = 1.0

            speed_score = float(v) / max(cfg.max_speed, 1e-6)
            total = (
                cfg.to_goal_gain * heading_score
                + cfg.obstacle_gain * obs_score
                + cfg.speed_gain * speed_score
            )
            if total > best_score:
                best_score = total
                best_u = (float(v), float(w))
                best_traj = traj

    return best_u[0], best_u[1], best_traj


def simulate_dwa(
    start: Tuple[float, float, float] = (0.0, 0.0, math.pi / 4.0),
    goal: Tuple[float, float] = (10.0, 10.0),
    max_steps: int = 260,
) -> Tuple[np.ndarray, List[np.ndarray], np.ndarray, DWAConfig]:
    """Run closed-loop DWA navigation through an obstacle field."""
    cfg = DWAConfig()
    obstacles = np.array(
        [
            [2.2, 2.0],
            [3.5, 4.5],
            [5.0, 3.8],
            [5.8, 6.2],
            [7.5, 6.8],
            [7.2, 8.6],
            [4.2, 7.0],
            [8.8, 4.5],
        ],
        dtype=float,
    )
    state = np.array([start[0], start[1], start[2], 0.0, 0.0], dtype=float)
    history: List[np.ndarray] = [state.copy()]
    rollouts: List[np.ndarray] = [np.tile(state, (2, 1))]

    for _ in range(max_steps):
        if math.hypot(goal[0] - state[0], goal[1] - state[1]) <= cfg.robot_radius:
            break
        v, w, traj = dwa_control(state, goal, obstacles, cfg)
        state = motion_step(state, v, w, cfg.dt)
        history.append(state.copy())
        rollouts.append(traj)

    return np.array(history), rollouts, obstacles, cfg


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate DWA navigation and active predicted trajectory."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.patches import Circle
    import matplotlib.pyplot as plt

    goal = (10.0, 10.0)
    hist, rollouts, obstacles, cfg = simulate_dwa(goal=goal)

    fig, ax = plt.subplots(figsize=(6.8, 6.8))
    ax.set_xlim(-1.0, 11.5)
    ax.set_ylim(-1.0, 11.5)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("Dynamic Window Approach (DWA) Obstacle Avoidance")

    for ox, oy in obstacles:
        ax.add_patch(Circle((ox, oy), cfg.robot_radius, color="slategray", alpha=0.35))
        ax.plot(ox, oy, "ks", markersize=6)
    ax.plot(goal[0], goal[1], "r*", markersize=13, label="Goal")

    (traj_line,) = ax.plot([], [], "b-", lw=2.0, label="Robot path")
    (pred_line,) = ax.plot([], [], "g--", lw=1.5, label="Chosen rollout")
    robot_circle = Circle((hist[0, 0], hist[0, 1]), cfg.robot_radius, fill=False, ec="blue", lw=2.0)
    ax.add_patch(robot_circle)
    ax.legend(loc="upper left", fontsize=8.5)

    stride = max(1, len(hist) // 60)
    frames = list(range(0, len(hist), stride))

    def update(k: int):
        traj_line.set_data(hist[: k + 1, 0], hist[: k + 1, 1])
        pred_line.set_data(rollouts[k][:, 0], rollouts[k][:, 1])
        robot_circle.center = (hist[k, 0], hist[k, 1])
        return traj_line, pred_line, robot_circle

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

    parser = argparse.ArgumentParser(description="DWA Local Planner Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    hist, _, obs, cfg = simulate_dwa()
    dist_goal = math.hypot(10.0 - hist[-1, 0], 10.0 - hist[-1, 1])
    print(f"DWA: steps={len(hist)}, final_goal_dist={dist_goal:.3f} m")
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
