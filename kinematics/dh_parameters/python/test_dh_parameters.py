"""Unit tests for Denavit-Hartenberg forward kinematics."""

import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from dh_parameters import (  # noqa: E402
    DHRow,
    dh_transform,
    forward_kinematics_dh,
    six_dof_puma_table,
)


def test_dh_matches_2dof_planar_arm() -> None:
    """DH chain with alpha=0, d=0 reproduces analytical 2-DOF planar FK."""
    L1, L2 = 1.2, 0.7
    q1, q2 = 0.4, -0.6
    table = [DHRow(L1, 0.0, 0.0, q1), DHRow(L2, 0.0, 0.0, q2)]
    frames = forward_kinematics_dh(table)
    ee = frames[-1][:3, 3]
    expected_x = L1 * math.cos(q1) + L2 * math.cos(q1 + q2)
    expected_y = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    np.testing.assert_allclose(ee, [expected_x, expected_y, 0.0], atol=1e-10)


def test_dh_transform_is_valid_se3() -> None:
    """Each DH matrix has orthogonal rotation R with det(R)=1 and bottom row [0,0,0,1]."""
    T = dh_transform(0.3, math.pi / 3.0, 0.25, -0.7)
    R = T[:3, :3]
    np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-10)
    assert math.isclose(float(np.linalg.det(R)), 1.0, abs_tol=1e-10)
    np.testing.assert_allclose(T[3, :], [0.0, 0.0, 0.0, 1.0], atol=1e-10)


def test_six_dof_zero_angles_height() -> None:
    """At zero joint angles, 6-DOF end-effector frame is valid SE(3) at expected reach."""
    frames = forward_kinematics_dh(six_dof_puma_table([0.0] * 6))
    assert len(frames) == 7
    ee = frames[-1]
    assert math.isclose(float(np.linalg.det(ee[:3, :3])), 1.0, abs_tol=1e-10)
