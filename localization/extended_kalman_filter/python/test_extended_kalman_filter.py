"""Unit tests for Extended Kalman Filter localization."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from extended_kalman_filter import ExtendedKalmanFilter, simulate_ekf  # noqa: E402


def test_ekf_beats_dead_reckoning() -> None:
    """EKF localization error is lower than odometry-only dead reckoning."""
    truth, dr, est, covs, _ = simulate_ekf(n_steps=120, seed=42)
    dr_err = float(np.mean(np.linalg.norm(dr[:, :2] - truth[:, :2], axis=1)))
    ekf_err = float(np.mean(np.linalg.norm(est[:, :2] - truth[:, :2], axis=1)))
    assert ekf_err < dr_err
    assert ekf_err < 0.25

    for P in covs:
        np.testing.assert_allclose(P, P.T, atol=1e-10)
        assert np.all(np.linalg.eigvalsh(P) > 0.0)


def test_ekf_recovers_from_wrong_initial_guess() -> None:
    """EKF converges toward true pose even starting several meters off."""
    guess = np.array([-3.0, 2.5, 0.6], dtype=float)
    truth, _, est, _, _ = simulate_ekf(n_steps=100, seed=42, initial_guess=guess)
    final_err = float(np.linalg.norm(est[-1, :2] - truth[-1, :2]))
    assert final_err < 0.25


def test_ekf_bearing_wrap_continuity() -> None:
    """EKF handles observations across the +-pi branch cut smoothly."""
    ekf = ExtendedKalmanFilter(x0=np.array([0.0, 0.0, np.pi - 0.05]))
    # Landmark at (+5, 0) is behind robot -> expected bearing is -pi + 0.05.
    # Measured bearing +pi - 0.05 is only 0.10 rad away across +-pi branch cut.
    ekf.update_landmark(z_range=5.0, z_bearing=np.pi - 0.05, landmark=(5.0, 0.0))
    assert -np.pi <= ekf.x[2] <= np.pi
    assert abs(abs(ekf.x[2]) - np.pi) < 0.2
