"""Extended Kalman Filter (EKF) for 2D range-bearing landmark localization."""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import List, Optional, Sequence, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from transforms import angle_wrap  # noqa: E402

Landmark = Tuple[float, float]


class ExtendedKalmanFilter:
    """EKF localizing a 2D unicycle robot [x, y, theta] with range-bearing landmarks."""

    def __init__(
        self,
        x0: Optional[np.ndarray] = None,
        p0: Optional[np.ndarray] = None,
        q_diag: Tuple[float, float, float] = (0.02, 0.02, 0.01),
        r_diag: Tuple[float, float] = (0.15**2, (math.radians(3.0)) ** 2),
    ) -> None:
        self.x = (
            np.zeros(3, dtype=float)
            if x0 is None
            else np.asarray(x0, dtype=float).reshape(3)
        )
        self.P = (
            np.diag([0.5, 0.5, 0.2])
            if p0 is None
            else np.asarray(p0, dtype=float).reshape(3, 3)
        )
        self.Q = np.diag(q_diag).astype(float)
        self.R = np.diag(r_diag).astype(float)

    def predict(self, v: float, omega: float, dt: float) -> Tuple[np.ndarray, np.ndarray]:
        """Propagate state [x, y, theta] and covariance using unicycle motion model."""
        theta = float(self.x[2])
        self.x = np.array(
            [
                self.x[0] + v * math.cos(theta) * dt,
                self.x[1] + v * math.sin(theta) * dt,
                angle_wrap(theta + omega * dt),
            ],
            dtype=float,
        )
        G = np.array(
            [
                [1.0, 0.0, -v * math.sin(theta) * dt],
                [0.0, 1.0, v * math.cos(theta) * dt],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        self.P = G @ self.P @ G.T + self.Q
        return self.x.copy(), self.P.copy()

    def update_landmark(
        self, z_range: float, z_bearing: float, landmark: Landmark
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Fuse a single range-bearing measurement to a known landmark."""
        dx = landmark[0] - float(self.x[0])
        dy = landmark[1] - float(self.x[1])
        q = max(dx * dx + dy * dy, 1e-12)
        r_pred = math.sqrt(q)
        b_pred = angle_wrap(math.atan2(dy, dx) - float(self.x[2]))

        y = np.array(
            [z_range - r_pred, angle_wrap(z_bearing - b_pred)],
            dtype=float,
        )
        H = np.array(
            [
                [-dx / r_pred, -dy / r_pred, 0.0],
                [dy / q, -dx / q, -1.0],
            ],
            dtype=float,
        )
        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + K @ y
        self.x[2] = angle_wrap(float(self.x[2]))
        i_kh = np.eye(3, dtype=float) - K @ H
        self.P = i_kh @ self.P @ i_kh.T + K @ self.R @ K.T
        return self.x.copy(), self.P.copy()


def simulate_ekf(
    n_steps: int = 120,
    dt: float = 0.1,
    seed: int = 42,
    initial_guess: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, List[Landmark]]:
    """Simulate robot driving in a circle observing 4 known landmarks."""
    rng = np.random.default_rng(seed)
    landmarks: List[Landmark] = [(0.0, 4.0), (8.0, 4.0), (8.0, -4.0), (0.0, -4.0)]

    x_true = np.array([0.0, 0.0, 0.0], dtype=float)
    x_dr = x_true.copy()
    ekf = ExtendedKalmanFilter(
        x0=x_true.copy() if initial_guess is None else initial_guess,
        p0=np.diag([2.0, 2.0, 0.5]),
    )

    truth = np.zeros((n_steps, 3))
    dead_reck = np.zeros((n_steps, 3))
    est = np.zeros((n_steps, 3))
    covs = np.zeros((n_steps, 3, 3))

    v_cmd, omega_cmd = 1.2, 0.35
    for k in range(n_steps):
        # True state advances cleanly; odometry input has noise
        x_true = np.array(
            [
                x_true[0] + v_cmd * math.cos(x_true[2]) * dt,
                x_true[1] + v_cmd * math.sin(x_true[2]) * dt,
                angle_wrap(x_true[2] + omega_cmd * dt),
            ]
        )
        v_noisy = v_cmd + float(rng.normal(0.0, 0.12))
        w_noisy = omega_cmd + float(rng.normal(0.0, 0.06))

        x_dr = np.array(
            [
                x_dr[0] + v_noisy * math.cos(x_dr[2]) * dt,
                x_dr[1] + v_noisy * math.sin(x_dr[2]) * dt,
                angle_wrap(x_dr[2] + w_noisy * dt),
            ]
        )
        ekf.predict(v_noisy, w_noisy, dt)

        for lm in landmarks:
            dx = lm[0] - x_true[0]
            dy = lm[1] - x_true[1]
            r_meas = math.hypot(dx, dy) + float(rng.normal(0.0, 0.15))
            b_meas = angle_wrap(math.atan2(dy, dx) - x_true[2] + float(rng.normal(0.0, math.radians(3.0))))
            ekf.update_landmark(r_meas, b_meas, lm)

        truth[k] = x_true
        dead_reck[k] = x_dr
        est[k] = ekf.x
        covs[k] = ekf.P

    return truth, dead_reck, est, covs, landmarks


def _ellipse_xy(cov2: np.ndarray, mean2: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    eigvals, eigvecs = np.linalg.eigh(cov2)
    eigvals = np.maximum(eigvals, 1e-12)
    r = np.sqrt(5.991 * eigvals)
    t = np.linspace(0.0, 2.0 * np.pi, 40)
    pts = (eigvecs @ np.vstack([r[0] * np.cos(t), r[1] * np.sin(t)])).T + mean2
    return pts[:, 0], pts[:, 1]


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate EKF vs dead reckoning with 95% uncertainty ellipse."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    truth, dr, est, covs, landmarks = simulate_ekf(seed=42)
    fig, ax = plt.subplots(figsize=(7, 6.5))
    ax.set_xlim(-2.5, 9.5)
    ax.set_ylim(-5.5, 9.0)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("EKF Localization vs Dead Reckoning (seed=42)")

    lm_arr = np.array(landmarks)
    ax.plot(lm_arr[:, 0], lm_arr[:, 1], "k^", markersize=10, label="Landmarks")
    (tr_line,) = ax.plot([], [], "k-", lw=2.0, label="Truth")
    (dr_line,) = ax.plot([], [], "r--", lw=1.4, label="Dead reckoning")
    (ekf_line,) = ax.plot([], [], "b-", lw=2.0, label="EKF estimate")
    (ell_line,) = ax.plot([], [], "g-", lw=1.5, label="95% covariance")
    ax.legend(loc="upper left", fontsize=8.5)

    stride = 2
    frames = list(range(1, len(truth) + 1, stride))

    def update(n: int):
        tr_line.set_data(truth[:n, 0], truth[:n, 1])
        dr_line.set_data(dr[:n, 0], dr[:n, 1])
        ekf_line.set_data(est[:n, 0], est[:n, 1])
        ex, ey = _ellipse_xy(covs[n - 1, :2, :2], est[n - 1, :2])
        ell_line.set_data(ex, ey)
        return tr_line, dr_line, ekf_line, ell_line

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

    parser = argparse.ArgumentParser(description="EKF Localization Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    tr, dr, es, _, _ = simulate_ekf(seed=42)
    dr_rmse = float(np.sqrt(np.mean(np.sum((dr[:, :2] - tr[:, :2]) ** 2, axis=1))))
    ekf_rmse = float(np.sqrt(np.mean(np.sum((es[:, :2] - tr[:, :2]) ** 2, axis=1))))
    print(f"EKF RMSE — dead reckoning: {dr_rmse:.4f} m, EKF: {ekf_rmse:.4f} m")

    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
