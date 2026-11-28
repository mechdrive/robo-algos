"""2D Constant-Velocity Kalman Filter with covariance ellipse visualization."""

from __future__ import annotations

from pathlib import Path
from typing import Optional, Tuple

import numpy as np


class KalmanFilter2D:
    """Linear 2D constant-velocity Kalman Filter: state [x, y, vx, vy]."""

    def __init__(
        self,
        dt: float = 0.1,
        process_var: float = 0.25,
        meas_var: float = 0.5,
        x0: Optional[np.ndarray] = None,
        p0: Optional[np.ndarray] = None,
    ) -> None:
        if dt <= 0.0:
            raise ValueError("dt must be positive.")
        self.dt = float(dt)
        self.F = np.array(
            [
                [1.0, 0.0, self.dt, 0.0],
                [0.0, 1.0, 0.0, self.dt],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        self.H = np.array(
            [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
            ],
            dtype=float,
        )
        # Continuous white-noise acceleration discretization
        dt2 = self.dt**2
        dt3 = self.dt**3
        dt4 = self.dt**4
        q_block = np.array(
            [
                [0.25 * dt4, 0.0, 0.5 * dt3, 0.0],
                [0.0, 0.25 * dt4, 0.0, 0.5 * dt3],
                [0.5 * dt3, 0.0, dt2, 0.0],
                [0.0, 0.5 * dt3, 0.0, dt2],
            ],
            dtype=float,
        )
        self.Q = float(process_var) * q_block
        self.R = float(meas_var) * np.eye(2, dtype=float)

        self.x = (
            np.zeros(4, dtype=float)
            if x0 is None
            else np.asarray(x0, dtype=float).reshape(4)
        )
        self.P = (
            np.eye(4, dtype=float) * 5.0
            if p0 is None
            else np.asarray(p0, dtype=float).reshape(4, 4)
        )

    def predict(self) -> Tuple[np.ndarray, np.ndarray]:
        """Propagate state and covariance forward by dt."""
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        return self.x.copy(), self.P.copy()

    def update(self, z: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Update state with 2D position measurement [zx, zy]."""
        z_vec = np.asarray(z, dtype=float).reshape(2)
        y = z_vec - self.H @ self.x
        s = self.H @ self.P @ self.H.T + self.R
        k = self.P @ self.H.T @ np.linalg.inv(s)
        self.x = self.x + k @ y
        i_kh = np.eye(4, dtype=float) - k @ self.H
        self.P = i_kh @ self.P @ i_kh.T + k @ self.R @ k.T
        return self.x.copy(), self.P.copy()


def simulate_2d_kf(
    n_steps: int = 80,
    dt: float = 0.1,
    seed: int = 42,
    x0_guess: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Simulate a smoothly curving 2D robot tracked by KalmanFilter2D."""
    rng = np.random.default_rng(seed)
    meas_std = 0.65
    kf = KalmanFilter2D(dt=dt, process_var=0.8, meas_var=meas_std**2, x0=x0_guess)

    truth = np.zeros((n_steps, 4))
    meas = np.zeros((n_steps, 2))
    est = np.zeros((n_steps, 4))
    covs = np.zeros((n_steps, 4, 4))

    for k in range(n_steps):
        t = k * dt
        x_true = 1.5 * t
        y_true = 2.0 * np.sin(0.5 * t)
        vx_true = 1.5
        vy_true = 1.0 * np.cos(0.5 * t)
        truth[k] = [x_true, y_true, vx_true, vy_true]

        z = np.array([x_true, y_true]) + rng.normal(0.0, meas_std, size=2)
        meas[k] = z

        kf.predict()
        x_hat, p_hat = kf.update(z)
        est[k] = x_hat
        covs[k] = p_hat

    return truth, meas, est, covs


def covariance_ellipse_points(cov_2x2: np.ndarray, mean: np.ndarray, n_pts: int = 40) -> Tuple[np.ndarray, np.ndarray]:
    """Return (xs, ys) for the 95% confidence ellipse (chi2 = 5.991)."""
    eigvals, eigvecs = np.linalg.eigh(cov_2x2)
    eigvals = np.maximum(eigvals, 1e-12)
    chi2_95 = 5.991
    radii = np.sqrt(chi2_95 * eigvals)
    angles = np.linspace(0.0, 2.0 * np.pi, n_pts)
    circle = np.vstack([radii[0] * np.cos(angles), radii[1] * np.sin(angles)])
    pts = (eigvecs @ circle).T + mean
    return pts[:, 0], pts[:, 1]


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate 2D KF trajectory and 95% covariance ellipse."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    truth, meas, est, covs = simulate_2d_kf(seed=42)

    fig, ax = plt.subplots(figsize=(7.5, 5.5))
    ax.set_xlim(min(meas[:, 0]) - 1.0, max(meas[:, 0]) + 1.0)
    ax.set_ylim(min(meas[:, 1]) - 1.2, max(meas[:, 1]) + 1.2)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("2D Constant-Velocity Kalman Filter (95% Covariance Ellipse)")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")

    (true_line,) = ax.plot([], [], "k-", lw=2.0, label="Truth")
    (meas_pts,) = ax.plot([], [], "r.", alpha=0.55, label="Noisy measurements")
    (est_line,) = ax.plot([], [], "b-", lw=2.0, label="KF estimate")
    (ell_line,) = ax.plot([], [], "g--", lw=1.5, label="95% covariance")
    ax.legend(loc="upper left", fontsize=8.5)

    def update(k: int):
        i = k + 1
        true_line.set_data(truth[:i, 0], truth[:i, 1])
        meas_pts.set_data(meas[:i, 0], meas[:i, 1])
        est_line.set_data(est[:i, 0], est[:i, 1])
        ex, ey = covariance_ellipse_points(covs[k, :2, :2], est[k, :2])
        ell_line.set_data(ex, ey)
        return true_line, meas_pts, est_line, ell_line

    anim = FuncAnimation(fig, update, frames=len(truth), interval=60, blit=True)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=18))
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="2D Kalman Filter Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    tr, ms, es, _ = simulate_2d_kf(seed=42)
    meas_err = np.mean(np.linalg.norm(ms - tr[:, :2], axis=1))
    est_err = np.mean(np.linalg.norm(es[:, :2] - tr[:, :2], axis=1))
    print(f"2D KF Mean Position Error — raw: {meas_err:.4f} m, KF: {est_err:.4f} m")

    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
