"""Unit tests for 2D EKF-SLAM."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from ekf_slam import EKFSLAM, simulate_ekf_slam  # noqa: E402


def test_ekf_slam_beats_dead_reckoning_and_maps_landmarks() -> None:
    """EKF-SLAM has lower pose error than dead reckoning and localizes landmarks."""
    truth, dr, est, est_lms, true_lms = simulate_ekf_slam(n_steps=160, seed=42)
    dr_err = float(np.mean(np.linalg.norm(dr[:, :2] - truth[:, :2], axis=1)))
    slam_err = float(np.mean(np.linalg.norm(est[:, :2] - truth[:, :2], axis=1)))
    lm_err = float(np.mean(np.linalg.norm(est_lms[-1] - true_lms, axis=1)))
    assert slam_err < dr_err
    assert lm_err < 0.6


def test_ekf_slam_initializes_landmark_from_first_observation() -> None:
    """First observation places landmark at inverse measurement coordinates."""
    slam = EKFSLAM(num_landmarks=1)
    slam.update(lm_id=0, z_range=5.0, z_bearing=0.0)
    np.testing.assert_allclose(slam.mu[3:5], [5.0, 0.0], atol=0.1)


def test_ekf_slam_covariance_remains_symmetric_psd() -> None:
    """Augmented covariance matrix stays symmetric and positive definite after updates."""
    slam = EKFSLAM(num_landmarks=2)
    slam.predict(1.0, 0.2, 0.1)
    slam.update(0, 4.0, 0.3)
    slam.update(1, 5.5, -0.4)
    np.testing.assert_allclose(slam.P, slam.P.T, atol=1e-9)
    assert np.all(np.linalg.eigvalsh(slam.P) > 0.0)
