"""Unit tests for Particle Filter localization."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from particle_filter import ParticleFilter, simulate_particle_filter  # noqa: E402


def test_particle_filter_global_convergence() -> None:
    """Uniformly initialized particles converge onto the true robot pose."""
    truth, est, _, _ = simulate_particle_filter(n_steps=80, num_particles=300, seed=42)
    final_err = float(np.linalg.norm(est[-1, :2] - truth[-1, :2]))
    assert final_err < 0.6


def test_particle_filter_recovers_from_wrong_initial_guess() -> None:
    """Filter initialized far from truth converges once landmark ranges arrive."""
    truth, est, _, _ = simulate_particle_filter(
        n_steps=80, num_particles=350, seed=42, init_pose=(4.0, 2.0, 1.0)
    )
    final_err = float(np.linalg.norm(est[-1, :2] - truth[-1, :2]))
    assert final_err < 0.7


def test_particle_filter_weights_stay_normalized() -> None:
    """Weights always sum to 1 and remain non-negative."""
    pf = ParticleFilter(num_particles=100, init_pose=(0.0, 0.0, 0.0), seed=42)
    pf.update([4.0, 8.9], [(0.0, 4.0), (8.0, 4.0)])
    assert np.all(pf.weights >= 0.0)
    assert np.isclose(np.sum(pf.weights), 1.0, atol=1e-9)
