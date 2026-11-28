"""1D Kalman Filter for scalar state estimation from noisy measurements."""

from __future__ import annotations

from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np


class KalmanFilter1D:
    """Scalar discrete-time Kalman Filter (see THEORY.md)."""

    def __init__(
        self,
        x0: float = 0.0,
        p0: float = 1.0,
        q: float = 0.05,
        r: float = 1.0,
        a: float = 1.0,
        b: float = 1.0,
        c: float = 1.0,
    ) -> None:
        if p0 <= 0.0 or q < 0.0 or r <= 0.0:
            raise ValueError("Variances must satisfy p0 > 0, q >= 0, r > 0.")
        self.x = float(x0)
        self.p = float(p0)
        self.q = float(q)
        self.r = float(r)
        self.a = float(a)
        self.b = float(b)
        self.c = float(c)

    def predict(self, u: float = 0.0) -> Tuple[float, float]:
        """Time update: propagate mean and variance forward."""
        self.x = self.a * self.x + self.b * float(u)
        self.p = (self.a * self.a) * self.p + self.q
        return self.x, self.p

    def update(self, z: float) -> Tuple[float, float]:
        """Measurement update: fuse scalar measurement z."""
        innovation = float(z) - self.c * self.x
        s = (self.c * self.c) * self.p + self.r
        k = (self.p * self.c) / s
        self.x = self.x + k * innovation
        self.p = (1.0 - k * self.c) * self.p
        return self.x, self.p


def simulate_1d_tracking(
    n_steps: int = 80,
    dt: float = 0.1,
    velocity: float = 1.0,
    process_std: float = 0.05,
    meas_std: float = 0.8,
    x0_guess: float = -4.0,
    seed: int = 42,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Simulate 1D position tracking with noisy velocity steps and measurements."""
    rng = np.random.default_rng(seed)
    kf = KalmanFilter1D(
        x0=x0_guess,
        p0=10.0,
        q=max(process_std**2, 1e-4),
        r=meas_std**2,
    )

    t = np.arange(n_steps) * dt
    truth = np.zeros(n_steps)
    meas = np.zeros(n_steps)
    est = np.zeros(n_steps)
    std = np.zeros(n_steps)

    x_true = 0.0
    for k in range(n_steps):
        u = velocity * dt
        x_true = x_true + u + float(rng.normal(0.0, process_std))
        z = x_true + float(rng.normal(0.0, meas_std))

        kf.predict(u=u)
        x_hat, p_hat = kf.update(z)

        truth[k] = x_true
        meas[k] = z
        est[k] = x_hat
        std[k] = float(np.sqrt(p_hat))

    return t, truth, meas, est, std


def main(save_path: Optional[str] = None, show: bool = True) -> None:
    """Run 1D Kalman Filter simulation and plot truth, measurements, and ±2σ band."""
    import matplotlib.pyplot as plt

    t, truth, meas, est, std = simulate_1d_tracking()
    rmse_meas = float(np.sqrt(np.mean((meas - truth) ** 2)))
    rmse_est = float(np.sqrt(np.mean((est - truth) ** 2)))
    print(f"1D KF RMSE — raw measurement: {rmse_meas:.4f} m, KF estimate: {rmse_est:.4f} m")

    fig, ax = plt.subplots(figsize=(9, 4.8))
    ax.plot(t, truth, "k-", lw=2.0, label="True position")
    ax.plot(t, meas, "r.", alpha=0.65, label=f"Noisy measurements (RMSE={rmse_meas:.2f} m)")
    ax.plot(t, est, "b-", lw=2.0, label=f"KF estimate (RMSE={rmse_est:.2f} m)")
    ax.fill_between(t, est - 2.0 * std, est + 2.0 * std, color="skyblue", alpha=0.35, label="±2σ confidence")
    ax.set_title("1D Kalman Filter Position Estimation (seed=42)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position (m)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", fontsize=8.5)
    plt.tight_layout()

    out = save_path or str(Path(__file__).resolve().parent.parent / "assets" / "demo.png")
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out, dpi=150)
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="1D Kalman Filter Demo")
    parser.add_argument("--save", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()
    main(save_path=args.save, show=not args.no_show)
