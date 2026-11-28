"""
Tests for inverse_kinematics.py — 2-DOF Planar Arm
====================================================

Run with:  pytest test_inverse_kinematics.py -v
"""

import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from inverse_kinematics import (  # noqa: E402
    forward_kinematics,
    inverse_kinematics,
    is_reachable,
)

TOL = 1e-8
L1, L2 = 1.0, 0.8


# ------------------------------------------------------------------ helpers
def _angles_reach_target(q1, q2, x, y, l1=L1, l2=L2):
    """Assert that FK(q1, q2) ≈ (x, y)."""
    fx, fy = forward_kinematics(q1, q2, l1, l2)
    assert fx == pytest.approx(x, abs=TOL), f"x mismatch: {fx} vs {x}"
    assert fy == pytest.approx(y, abs=TOL), f"y mismatch: {fy} vs {y}"


# ------------------------------------------------------------------ tests

class TestRoundTrip:
    """IK(FK(angles)) should return the original target."""

    @pytest.mark.parametrize("q1, q2", [
        (0.3, 0.7),
        (-0.5, 1.2),
        (1.0, -0.8),
        (math.pi / 4, math.pi / 3),
        (0.0, 0.0),  # fully extended singularity
    ])
    def test_round_trip(self, q1, q2):
        x, y = forward_kinematics(q1, q2, L1, L2)
        (q1_u, q2_u), (q1_d, q2_d) = inverse_kinematics(x, y, L1, L2)
        # At least one solution must match FK target
        _angles_reach_target(q1_u, q2_u, x, y)
        _angles_reach_target(q1_d, q2_d, x, y)


class TestBothSolutionsValid:
    """Both elbow-up and elbow-down must reach the target."""

    @pytest.mark.parametrize("x, y", [
        (1.0, 0.5),
        (0.3, 1.2),
        (-0.6, 0.8),
        (0.0, 1.0),
        (-1.0, -0.5),
    ])
    def test_both_solutions(self, x, y):
        (q1_u, q2_u), (q1_d, q2_d) = inverse_kinematics(x, y, L1, L2)
        _angles_reach_target(q1_u, q2_u, x, y)
        _angles_reach_target(q1_d, q2_d, x, y)


class TestUnreachable:
    """Targets outside the workspace must raise ValueError."""

    def test_too_far(self):
        with pytest.raises(ValueError, match="unreachable"):
            inverse_kinematics(3.0, 0.0, L1, L2)

    def test_too_close(self):
        # Inner boundary for L1=1, L2=0.8 is 0.2
        with pytest.raises(ValueError, match="unreachable"):
            inverse_kinematics(0.05, 0.0, L1, L2)

    def test_negative_coords_too_far(self):
        with pytest.raises(ValueError, match="unreachable"):
            inverse_kinematics(-2.0, -2.0, L1, L2)


class TestBoundary:
    """Points on the workspace boundary (singularities)."""

    def test_fully_extended(self):
        """Target at outer boundary: r = L1 + L2."""
        x, y = L1 + L2, 0.0
        (q1_u, q2_u), (q1_d, q2_d) = inverse_kinematics(x, y, L1, L2)
        # Both solutions collapse — q2 ≈ 0
        assert q2_u == pytest.approx(0.0, abs=1e-6)
        assert q2_d == pytest.approx(0.0, abs=1e-6)
        _angles_reach_target(q1_u, q2_u, x, y)

    def test_fully_folded(self):
        """Target at inner boundary: r = |L1 - L2|."""
        r = abs(L1 - L2)
        x, y = r, 0.0
        (q1_u, q2_u), (q1_d, q2_d) = inverse_kinematics(x, y, L1, L2)
        # q2 ≈ ±π
        assert abs(abs(q2_u) - math.pi) < 1e-6 or abs(abs(q2_d) - math.pi) < 1e-6
        _angles_reach_target(q1_u, q2_u, x, y)

    def test_equal_links_origin(self):
        """When L1 == L2 the arm can reach the origin."""
        L = 1.0
        (q1_u, q2_u), (q1_d, q2_d) = inverse_kinematics(0.0, 0.0, L, L)
        _angles_reach_target(q1_u, q2_u, 0.0, 0.0, L, L)


class TestElbowUpDown:
    """Verify that elbow-up has q2 > 0 and elbow-down has q2 < 0."""

    @pytest.mark.parametrize("x, y", [
        (1.0, 0.5),
        (0.5, 1.0),
        (-0.5, 0.8),
    ])
    def test_elbow_signs(self, x, y):
        (q1_u, q2_u), (q1_d, q2_d) = inverse_kinematics(x, y, L1, L2)
        assert q2_u >= -1e-9, f"Elbow-up q2 should be ≥ 0, got {q2_u}"
        assert q2_d <= 1e-9, f"Elbow-down q2 should be ≤ 0, got {q2_d}"


class TestReachableFunction:
    """is_reachable should agree with IK success/failure."""

    def test_reachable_true(self):
        assert is_reachable(1.0, 0.5, L1, L2) is True

    def test_reachable_false_far(self):
        assert is_reachable(5.0, 0.0, L1, L2) is False

    def test_reachable_boundary(self):
        assert is_reachable(L1 + L2, 0.0, L1, L2) is True
        assert is_reachable(abs(L1 - L2), 0.0, L1, L2) is True


class TestInvalidInputs:
    """Edge cases for bad inputs."""

    def test_negative_link_length(self):
        with pytest.raises(ValueError, match="positive"):
            inverse_kinematics(1.0, 0.0, -1.0, 1.0)

    def test_zero_link_length(self):
        with pytest.raises(ValueError, match="positive"):
            inverse_kinematics(1.0, 0.0, 0.0, 1.0)
