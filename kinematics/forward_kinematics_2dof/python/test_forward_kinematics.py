"""
Tests for forward_kinematics.py
================================
Run with:  pytest test_forward_kinematics.py -v
"""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))

from forward_kinematics import forward_kinematics, get_arm_points  # noqa: E402

TOLERANCE = 1e-9


class TestForwardKinematics:
    """Unit tests for the 2-DOF planar FK function."""

    # ------------------------------------------------------------------
    # Test 1: Both angles zero → arm stretched along +x
    # ------------------------------------------------------------------
    def test_zero_angles(self):
        """q1=0, q2=0 → end-effector at (L1+L2, 0)."""
        fk = forward_kinematics(0.0, 0.0, L1=1.0, L2=1.0)
        assert fk["base"] == (0.0, 0.0)
        assert math.isclose(fk["joint1"][0], 1.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["joint1"][1], 0.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][0], 2.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][1], 0.0, abs_tol=TOLERANCE)

    # ------------------------------------------------------------------
    # Test 2: q1=90°, q2=0 → arm stretched along +y
    # ------------------------------------------------------------------
    def test_q1_90_q2_0(self):
        """q1=π/2, q2=0 → end-effector at (0, L1+L2)."""
        fk = forward_kinematics(math.pi / 2, 0.0, L1=1.0, L2=1.0)
        assert math.isclose(fk["joint1"][0], 0.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["joint1"][1], 1.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][0], 0.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][1], 2.0, abs_tol=TOLERANCE)

    # ------------------------------------------------------------------
    # Test 3: q1=0, q2=90° → link 2 perpendicular to link 1
    # ------------------------------------------------------------------
    def test_q1_0_q2_90(self):
        """q1=0, q2=π/2 → EE at (L1, L2)."""
        fk = forward_kinematics(0.0, math.pi / 2, L1=1.0, L2=1.0)
        assert math.isclose(fk["end_effector"][0], 1.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][1], 1.0, abs_tol=TOLERANCE)

    # ------------------------------------------------------------------
    # Test 4: q1=0, q2=180° → arm folded back, EE at origin
    # ------------------------------------------------------------------
    def test_q1_0_q2_180(self):
        """q1=0, q2=π → EE folds back to (L1−L2, 0).  For L1=L2 that is origin."""
        fk = forward_kinematics(0.0, math.pi, L1=1.0, L2=1.0)
        assert math.isclose(fk["end_effector"][0], 0.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][1], 0.0, abs_tol=TOLERANCE)

    # ------------------------------------------------------------------
    # Test 5: Different link lengths
    # ------------------------------------------------------------------
    def test_different_link_lengths(self):
        """q1=0, q2=0, L1=2, L2=3 → EE at (5, 0)."""
        fk = forward_kinematics(0.0, 0.0, L1=2.0, L2=3.0)
        assert math.isclose(fk["joint1"][0], 2.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["joint1"][1], 0.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][0], 5.0, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][1], 0.0, abs_tol=TOLERANCE)

    # ------------------------------------------------------------------
    # Test 6: Symmetry — q1=45°, q2=−45° net angle = 0 for link 2
    # ------------------------------------------------------------------
    def test_symmetry(self):
        """q1=π/4, q2=−π/4 → link 2 is horizontal, EE.y equals joint1.y but EE.x > joint1.x."""
        fk = forward_kinematics(math.pi / 4, -math.pi / 4, L1=1.0, L2=1.0)
        # Link 2 net angle = 0 → horizontal
        expected_xe = math.cos(math.pi / 4) + 1.0  # L2 along +x
        expected_ye = math.sin(math.pi / 4)
        assert math.isclose(fk["end_effector"][0], expected_xe, abs_tol=TOLERANCE)
        assert math.isclose(fk["end_effector"][1], expected_ye, abs_tol=TOLERANCE)

    # ------------------------------------------------------------------
    # Test 7: get_arm_points returns correct lists
    # ------------------------------------------------------------------
    def test_get_arm_points(self):
        """get_arm_points must return three x and three y values matching FK."""
        q1, q2 = math.pi / 6, math.pi / 3
        xs, ys = get_arm_points(q1, q2)
        fk = forward_kinematics(q1, q2)

        assert len(xs) == 3
        assert len(ys) == 3
        assert math.isclose(xs[0], 0.0, abs_tol=TOLERANCE)
        assert math.isclose(ys[0], 0.0, abs_tol=TOLERANCE)
        assert math.isclose(xs[1], fk["joint1"][0], abs_tol=TOLERANCE)
        assert math.isclose(ys[1], fk["joint1"][1], abs_tol=TOLERANCE)
        assert math.isclose(xs[2], fk["end_effector"][0], abs_tol=TOLERANCE)
        assert math.isclose(ys[2], fk["end_effector"][1], abs_tol=TOLERANCE)
