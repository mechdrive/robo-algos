"""2D EKF-SLAM with known landmark correspondences."""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from transforms import angle_wrap  # noqa: E402


class EKFSLAM:
    """Joint robot + 2D landmark Extended Kalman Filter SLAM."""

    def __init__(
        self,
        num_landmarks: int,
        q_diag: Tuple[float, float, float] = (0.02, 0.02, 0.01),
        r_diag: Tuple[float, float] = (0.15**2, (math.radians(3.0)) ** 2),
    ) -> None:
        self.num_landmarks = num_landmarks
        self.dim = 3 + 2 * num_landmarks
        self.mu = np.zeros(self.dim, dtype=float)
        self.P = np.eye(self.dim, dtype=float) * 1e6
        self.P[:3, :3] = np.diag([0.05, 0.05, 0.02])
        self.observed: Dict[int, bool] = {}

        self.Q = np.diag(q_diag).astype(float)
        self.R = np.diag(r_diag).astype(float)

    def predict(self, v: float, omega: float, dt: float) -> None:
        """Propagate robot pose block and robot-landmark cross-covariance."""
        theta = float(self.mu[2])
        self.mu[0] += v * math.cos(theta) * dt
        self.mu[1] += v * math.sin(theta) * dt
        self.mu[2] = angle_wrap(theta + omega * dt)

        G_r = np.array(
            [
                [1.0, 0.0, -v * math.sin(theta) * dt],
                [0.0, 1.0, v * math.cos(theta) * dt],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        # Exploits block sparsity: P_rr = G_r P_rr G_r^T + Q, P_rm = G_r P_rm
        self.P[:3, :3] = G_r @ self.P[:3, :3] @ G_r.T + self.Q
        if self.num_landmarks > 0:
            self.P[:3, 3:] = G_r @ self.P[:3, 3:]
            self.P[3:, :3] = self.P[:3, 3:].T

    def update(self, lm_id: int, z_range: float, z_bearing: float) -> None:
        """Initialize or update landmark lm_id from range-bearing observation."""
        idx = 3 + 2 * lm_id
        if lm_id not in self.observed:
            ang = angle_wrap(float(self.mu[2]) + z_bearing)
            self.mu[idx] = float(self.mu[0]) + z_range * math.cos(ang)
            self.mu[idx + 1] = float(self.mu[1]) + z_range * math.sin(ang)
            self.observed[lm_id] = True

        dx = float(self.mu[idx] - self.mu[0])
        dy = float(self.mu[idx + 1] - self.mu[1])
        q = max(dx * dx + dy * dy, 1e-12)
        sqrt_q = math.sqrt(q)

        z_pred = np.array([sqrt_q, angle_wrap(math.atan2(dy, dx) - float(self.mu[2]))])
        y = np.array([z_range - z_pred[0], angle_wrap(z_bearing - z_pred[1])], dtype=float)

        H = np.zeros((2, self.dim), dtype=float)
        H[0, 0] = -dx / sqrt_q
        H[0, 1] = -dy / sqrt_q
        H[0, idx] = dx / sqrt_q
        H[0, idx + 1] = dy / sqrt_q

        H[1, 0] = dy / q
        H[1, 1] = -dx / q
        H[1, 2] = -1.0
        H[1, idx] = -dy / q
        H[1, idx + 1] = dx / q

        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.mu = self.mu + K @ y
        self.mu[2] = angle_wrap(float(self.mu[2]))
        i_kh = np.eye(self.dim, dtype=float) - K @ H
        self.P = i_kh @ self.P @ i_kh.T + K @ self.R @ K.T


def simulate_ekf_slam(
    n_steps: int = 160,
    dt: float = 0.1,
    seed: int = 42,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Simulate a loop trajectory observing 6 landmarks in sensor range."""
    rng = np.random.default_rng(seed)
    landmarks = np.array(
        [
            [2.0, 2.5],
            [4.0, 4.8],
            [0.5, 7.0],
            [-3.5, 5.2],
            [-4.0, 1.5],
            [0.5, -1.2],
        ],
        dtype=float,
    )
    slam = EKFSLAM(num_landmarks=len(landmarks))

    x_true = np.array([0.0, 0.0, 0.0], dtype=float)
    x_dr = x_true.copy()

    truth = np.zeros((n_steps, 3))
    dr = np.zeros((n_steps, 3))
    est_pose = np.zeros((n_steps, 3))
    est_lms = np.zeros((n_steps, len(landmarks), 2))

    v_cmd, w_cmd = 1.2, 0.4
    max_range = 6.5

    for k in range(n_steps):
        x_true = np.array(
            [
                x_true[0] + v_cmd * math.cos(x_true[2]) * dt,
                x_true[1] + v_cmd * math.sin(x_true[2]) * dt,
                angle_wrap(x_true[2] + w_cmd * dt),
            ]
        )
        v_n = v_cmd + float(rng.normal(0.0, 0.12))
        w_n = w_cmd + float(rng.normal(0.0, 0.06))
        x_dr = np.array(
            [
                x_dr[0] + v_n * math.cos(x_dr[2]) * dt,
                x_dr[1] + v_n * math.sin(x_dr[2]) * dt,
                angle_wrap(x_dr[2] + w_n * dt),
            ]
        )

        slam.predict(v_n, w_n, dt)
        for lm_id, (lx, ly) in enumerate(landmarks):
            dx = lx - x_true[0]
            dy = ly - x_true[1]
            dist = math.hypot(dx, dy)
            if dist <= max_range:
                r_m = dist + float(rng.normal(0.0, 0.12))
                b_m = angle_wrap(math.atan2(dy, dx) - x_true[2] + float(rng.normal(0.0, math.radians(2.5))))
                slam.update(lm_id, r_m, b_m)

        truth[k] = x_true
        dr[k] = x_dr
        est_pose[k] = slam.mu[:3]
        est_lms[k] = slam.mu[3:].reshape(-1, 2)

    return truth, dr, est_pose, est_lms, landmarks


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate EKF-SLAM mapping landmarks and correcting loop drift."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    truth, dr, est_pose, est_lms, landmarks = simulate_ekf_slam(seed=42)
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    ax.set_xlim(-5.5, 6.0)
    ax.set_ylim(-2.5, 8.5)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("2D EKF-SLAM: Robot Pose & Mapped Landmarks")

    ax.plot(landmarks[:, 0], landmarks[:, 1], "k*", markersize=12, label="True landmarks")
    (tr_line,) = ax.plot([], [], "k-", lw=2.0, label="True path")
    (dr_line,) = ax.plot([], [], "r--", lw=1.3, label="Dead reckoning")
    (est_line,) = ax.plot([], [], "b-", lw=2.0, label="EKF-SLAM pose")
    (lm_pts,) = ax.plot([], [], "go", markersize=8, fillstyle="none", mew=2, label="Mapped landmarks")
    ax.legend(loc="upper left", fontsize=8.5)

    frames = list(range(1, len(truth) + 1, 3))

    def update(n: int):
        tr_line.set_data(truth[:n, 0], truth[:n, 1])
        dr_line.set_data(dr[:n, 0], dr[:n, 1])
        est_line.set_data(est_pose[:n, 0], est_pose[:n, 1])
        lms_cur = est_lms[n - 1]
        lm_pts.set_data(lms_cur[:, 0], lms_cur[:, 1])
        return tr_line, dr_line, est_line, lm_pts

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

    parser = argparse.ArgumentParser(description="EKF-SLAM Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    tr, dr, es, lms_hist, lms_true = simulate_ekf_slam(seed=42)
    dr_err = float(np.mean(np.linalg.norm(dr[:, :2] - tr[:, :2], axis=1)))
    slam_err = float(np.mean(np.linalg.norm(es[:, :2] - tr[:, :2], axis=1)))
    lm_err = float(np.mean(np.linalg.norm(lms_hist[-1] - lms_true, axis=1)))
    print(f"EKF-SLAM: dr_err={dr_err:.3f} m, slam_err={slam_err:.3f} m, mean_lm_err={lm_err:.3f} m")
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
