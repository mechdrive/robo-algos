"""Unit tests for 6-DOF geometric Jacobian and Damped Least Squares IK."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "dh_parameters" / "python"))

from dh_parameters import forward_kinematics_dh, six_dof_puma_table  # noqa: E402
from jacobian_ik_6dof import (  # noqa: E402
    compute_geometric_jacobian,
    jacobian_ik_6dof,
    pose_error,
)


def test_6dof_ik_round_trip_pose() -> None:
    """Damped least squares IK recovers a reachable 6-DOF pose within tolerance."""
    q_true = np.array([0.4, 0.6, -0.5, 0.3, 0.7, -0.2])
    T_target = forward_kinematics_dh(six_dof_puma_table(q_true))[-1]

    q_init = np.array([0.1, 0.35, -0.25, 0.0, 0.4, 0.0])
    q_sol, ok, _, err = jacobian_ik_6dof(T_target, q_init=q_init, tol=1e-4)
    assert ok
    assert err < 1e-4

    T_reached = forward_kinematics_dh(six_dof_puma_table(q_sol))[-1]
    np.testing.assert_allclose(T_reached[:3, 3], T_target[:3, 3], atol=1e-4)
    np.testing.assert_allclose(T_reached[:3, :3], T_target[:3, :3], atol=1e-3)


def test_geometric_jacobian_matches_finite_difference_position() -> None:
    """Top 3 rows of geometric Jacobian match numerical finite differences."""
    q = np.array([0.3, 0.5, -0.4, 0.2, 0.6, -0.1])
    J, _ = compute_geometric_jacobian(q)
    eps = 1e-6
    J_num = np.zeros((3, 6))
    for i in range(6):
        qp = q.copy()
        qm = q.copy()
        qp[i] += eps
        qm[i] -= eps
        pp = forward_kinematics_dh(six_dof_puma_table(qp))[-1][:3, 3]
        pm = forward_kinematics_dh(six_dof_puma_table(qm))[-1][:3, 3]
        J_num[:, i] = (pp - pm) / (2.0 * eps)
    np.testing.assert_allclose(J[:3, :], J_num, atol=1e-6)


def test_unreachable_target_remains_bounded() -> None:
    """DLS IK handles far unreachable targets cleanly without NaNs or divergence."""
    T_far = np.eye(4)
    T_far[:3, 3] = [5.0, 0.0, 0.5]
    q_sol, ok, _, err = jacobian_ik_6dof(T_far, q_init=np.zeros(6), max_iter=60)
    assert not ok
    assert np.all(np.isfinite(q_sol))
    assert err > 1.0
    assert pose_error(forward_kinematics_dh(six_dof_puma_table(q_sol))[-1], T_far).shape == (6,)
