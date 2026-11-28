"""Particle Filter (Monte Carlo Localization) with low-variance resampling."""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import List, Optional, Sequence, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common" / "python"))

from transforms import angle_wrap  # noqa: E402

Landmark = Tuple[float, float]


class ParticleFilter:
    """2D Particle Filter for pose [x, y, theta] using range measurements."""

    def __init__(
        self,
        num_particles: int = 250,
        bounds: Tuple[float, float, float, float] = (-2.0, 10.0, -6.0, 6.0),
        init_pose: Optional[Tuple[float, float, float]] = None,
        init_std: Tuple[float, float, float] = (1.5, 1.5, 0.5),
        seed: int = 42,
    ) -> None:
        self.n = num_particles
        self.rng = np.random.default_rng(seed)
        if init_pose is None:
            xmin, xmax, ymin, ymax = bounds
            self.particles = np.column_stack(
                [
                    self.rng.uniform(xmin, xmax, size=self.n),
                    self.rng.uniform(ymin, ymax, size=self.n),
                    self.rng.uniform(-math.pi, math.pi, size=self.n),
                ]
            )
        else:
            self.particles = np.column_stack(
                [
                    self.rng.normal(init_pose[0], init_std[0], size=self.n),
                    self.rng.normal(init_pose[1], init_std[1], size=self.n),
                    np.array([angle_wrap(a) for a in self.rng.normal(init_pose[2], init_std[2], size=self.n)]),
                ]
            )
        self.weights = np.full(self.n, 1.0 / self.n, dtype=float)

    def predict(
        self,
        v: float,
        omega: float,
        dt: float,
        v_std: float = 0.15,
        omega_std: float = 0.08,
    ) -> None:
        """Sample motion model forward for all particles."""
        v_noisy = v + self.rng.normal(0.0, v_std, size=self.n)
        w_noisy = omega + self.rng.normal(0.0, omega_std, size=self.n)
        theta = self.particles[:, 2]
        self.particles[:, 0] += v_noisy * np.cos(theta) * dt
        self.particles[:, 1] += v_noisy * np.sin(theta) * dt
        new_theta = (theta + w_noisy * dt + np.pi) % (2.0 * np.pi) - np.pi
        self.particles[:, 2] = new_theta

    def update(
        self,
        ranges: Sequence[float],
        landmarks: Sequence[Landmark],
        range_std: float = 0.35,
    ) -> None:
        """Update particle weights from range observations and resample if needed."""
        log_w = np.log(np.maximum(self.weights, 1e-300))
        inv_2var = 1.0 / (2.0 * range_std * range_std)
        for z_r, (lx, ly) in zip(ranges, landmarks):
            dx = lx - self.particles[:, 0]
            dy = ly - self.particles[:, 1]
            pred_r = np.hypot(dx, dy)
            log_w -= ((z_r - pred_r) ** 2) * inv_2var

        log_w -= np.max(log_w)
        w = np.exp(log_w)
        w_sum = float(np.sum(w))
        if w_sum <= 1e-300:
            self.weights.fill(1.0 / self.n)
        else:
            self.weights = w / w_sum

        n_eff = 1.0 / float(np.sum(self.weights**2))
        if n_eff < 0.5 * self.n:
            self.systematic_resample()

    def systematic_resample(self) -> None:
        """Low-variance O(N) systematic resampling."""
        cdf = np.cumsum(self.weights)
        cdf[-1] = 1.0
        step = 1.0 / self.n
        r = float(self.rng.uniform(0.0, step))
        positions = r + np.arange(self.n) * step
        indices = np.searchsorted(cdf, positions)
        self.particles = self.particles[indices].copy()
        self.weights.fill(1.0 / self.n)

    def estimate(self) -> np.ndarray:
        """Weighted circular mean pose [x, y, theta]."""
        x = float(np.sum(self.weights * self.particles[:, 0]))
        y = float(np.sum(self.weights * self.particles[:, 1]))
        sin_sum = float(np.sum(self.weights * np.sin(self.particles[:, 2])))
        cos_sum = float(np.sum(self.weights * np.cos(self.particles[:, 2])))
        theta = math.atan2(sin_sum, cos_sum)
        return np.array([x, y, theta], dtype=float)


def simulate_particle_filter(
    n_steps: int = 80,
    dt: float = 0.1,
    num_particles: int = 300,
    seed: int = 42,
    init_pose: Optional[Tuple[float, float, float]] = None,
) -> Tuple[np.ndarray, np.ndarray, List[np.ndarray], List[Landmark]]:
    """Simulate particle filter converging onto a circular robot trajectory."""
    rng = np.random.default_rng(seed + 100)
    landmarks: List[Landmark] = [(0.0, 4.0), (8.0, 4.0), (8.0, -4.0), (0.0, -4.0)]
    x_true = np.array([0.0, 0.0, 0.0], dtype=float)

    pf = ParticleFilter(
        num_particles=num_particles,
        init_pose=init_pose,
        init_std=(2.5, 2.5, 0.8),
        seed=seed,
    )

    truth = np.zeros((n_steps, 3))
    est = np.zeros((n_steps, 3))
    snapshots: List[np.ndarray] = []

    v_cmd, w_cmd = 1.2, 0.35
    for k in range(n_steps):
        x_true = np.array(
            [
                x_true[0] + v_cmd * math.cos(x_true[2]) * dt,
                x_true[1] + v_cmd * math.sin(x_true[2]) * dt,
                angle_wrap(x_true[2] + w_cmd * dt),
            ]
        )
        v_noisy = v_cmd + float(rng.normal(0.0, 0.1))
        w_noisy = w_cmd + float(rng.normal(0.0, 0.05))
        pf.predict(v_noisy, w_noisy, dt)

        ranges = [
            math.hypot(lx - x_true[0], ly - x_true[1]) + float(rng.normal(0.0, 0.2))
            for lx, ly in landmarks
        ]
        pf.update(ranges, landmarks, range_std=0.35)

        truth[k] = x_true
        est[k] = pf.estimate()
        snapshots.append(pf.particles[:, :2].copy())

    return truth, est, snapshots, landmarks


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """Animate particles converging onto the true trajectory."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    truth, est, snaps, landmarks = simulate_particle_filter(seed=42)
    fig, ax = plt.subplots(figsize=(7, 6.2))
    ax.set_xlim(-3.0, 10.5)
    ax.set_ylim(-6.0, 8.0)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("Particle Filter Global Localization (seed=42)")

    lm_arr = np.array(landmarks)
    ax.plot(lm_arr[:, 0], lm_arr[:, 1], "k^", markersize=10, label="Landmarks")
    (pt_cloud,) = ax.plot([], [], ".", color="dodgerblue", markersize=4, alpha=0.45, label="Particles")
    (tr_line,) = ax.plot([], [], "k-", lw=2.0, label="Truth")
    (est_line,) = ax.plot([], [], "r-", lw=2.0, label="PF estimate")
    ax.legend(loc="upper left", fontsize=8.5)

    frames = list(range(0, len(truth), 2))

    def update(k: int):
        i = k + 1
        pt_cloud.set_data(snaps[k][:, 0], snaps[k][:, 1])
        tr_line.set_data(truth[:i, 0], truth[:i, 1])
        est_line.set_data(est[:i, 0], est[:i, 1])
        return pt_cloud, tr_line, est_line

    anim = FuncAnimation(fig, update, frames=frames, interval=70, blit=True)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=15))
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Particle Filter Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    tr, es, _, _ = simulate_particle_filter(seed=42)
    final_err = float(np.linalg.norm(es[-1, :2] - tr[-1, :2]))
    print(f"Particle Filter final position error: {final_err:.4f} m")

    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
