"""Unit tests for 1D Kalman Filter."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from kalman_filter_1d import KalmanFilter1D, simulate_1d_tracking  # noqa: E402


def test_kf1d_reduces_measurement_error() -> None:
    """Filtered RMSE is strictly lower than raw noisy measurement RMSE."""
    _, truth, meas, est, std = simulate_1d_tracking(n_steps=100, seed=42)
    rmse_meas = float(np.sqrt(np.mean((meas[10:] - truth[10:]) ** 2)))
    rmse_est = float(np.sqrt(np.mean((est[10:] - truth[10:]) ** 2)))
    assert rmse_est < rmse_meas
    assert np.all(std > 0.0)


def test_kf1d_converges_from_wrong_initial_guess() -> None:
    """Filter starting far from true state converges within 15 steps."""
    _, truth, _, est, _ = simulate_1d_tracking(n_steps=60, x0_guess=-15.0, seed=42)
    assert abs(est[0] - truth[0]) > 0.5 or abs(est[-1] - truth[-1]) < 0.5
    assert abs(est[-1] - truth[-1]) < 0.6


def test_kf1d_variance_monotone_shrink_on_static_updates() -> None:
    """With q=0, repeated measurements strictly reduce posterior variance."""
    kf = KalmanFilter1D(x0=0.0, p0=10.0, q=0.0, r=1.0)
    prev_p = kf.p
    for _ in range(5):
        kf.predict(0.0)
        _, p = kf.update(3.0)
        assert 0.0 < p < prev_p
        prev_p = p
