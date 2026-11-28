"""Unit tests for 2D constant-velocity Kalman Filter."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from kalman_filter_2d import KalmanFilter2D, simulate_2d_kf  # noqa: E402


def test_kf2d_reduces_position_error() -> None:
    """Filtered mean position error is smaller than raw measurement error."""
    truth, meas, est, covs = simulate_2d_kf(n_steps=80, seed=42)
    meas_err = float(np.mean(np.linalg.norm(meas[10:] - truth[10:, :2], axis=1)))
    est_err = float(np.mean(np.linalg.norm(est[10:, :2] - truth[10:, :2], axis=1)))
    assert est_err < meas_err

    # Covariance remains symmetric positive definite
    for P in covs:
        np.testing.assert_allclose(P, P.T, atol=1e-10)
        eigvals = np.linalg.eigvalsh(P)
        assert np.all(eigvals > 0.0)


def test_kf2d_converges_from_wrong_initial_guess() -> None:
    """Filter recovers from an initially far-off state guess."""
    guess = np.array([-8.0, 6.0, 0.0, 0.0])
    truth, _, est, _ = simulate_2d_kf(n_steps=70, seed=42, x0_guess=guess)
    final_err = float(np.linalg.norm(est[-1, :2] - truth[-1, :2]))
    assert final_err < 0.7


def test_kf2d_estimates_velocity() -> None:
    """Constant-velocity target produces accurate vx, vy estimates."""
    kf = KalmanFilter2D(dt=0.1, process_var=0.05, meas_var=0.05)
    for k in range(40):
        kf.predict()
        x_hat, _ = kf.update(np.array([2.0 * (k * 0.1), -1.0 * (k * 0.1)]))
    assert abs(x_hat[2] - 2.0) < 0.25
    assert abs(x_hat[3] - (-1.0)) < 0.25
