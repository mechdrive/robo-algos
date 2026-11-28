"""
test_transforms_2d.py — pytest suite for transforms_2d module.

Run:  pytest test_transforms_2d.py -v
"""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

# Import the module under test (same directory)
from transforms_2d import (  # noqa: E402
    rotation_matrix_2d,
    homogeneous_transform_2d,
    inverse_transform_2d,
    compose_transforms,
    transform_point,
)

TOL = 1e-10  # floating-point tolerance


# ---- Test 1: Identity rotation (θ = 0) ------------------------------------

def test_rotation_identity():
    """R(0) should be the 2×2 identity matrix."""
    R = rotation_matrix_2d(0.0)
    np.testing.assert_allclose(R, np.eye(2), atol=TOL)


# ---- Test 2: 90-degree rotation -------------------------------------------

def test_rotation_90_degrees():
    """R(π/2) should map (1, 0) → (0, 1)."""
    R = rotation_matrix_2d(np.pi / 2)
    result = R @ np.array([1.0, 0.0])
    np.testing.assert_allclose(result, np.array([0.0, 1.0]), atol=TOL)


# ---- Test 3: Orthogonality (R^T R = I, det R = 1) -------------------------

@pytest.mark.parametrize("theta", [0.0, np.pi / 6, np.pi / 4, np.pi / 3,
                                    np.pi / 2, np.pi, 3 * np.pi / 2, 5.5])
def test_orthogonality(theta):
    """R^T R should be I and det(R) should be 1 for any angle."""
    R = rotation_matrix_2d(theta)
    np.testing.assert_allclose(R.T @ R, np.eye(2), atol=TOL)
    assert abs(np.linalg.det(R) - 1.0) < TOL


# ---- Test 4: Inverse transform round-trip ----------------------------------

@pytest.mark.parametrize("theta, tx, ty", [
    (0.0,       0.0, 0.0),
    (np.pi / 4, 1.0, 2.0),
    (np.pi / 2, -3.0, 4.5),
    (1.234,     5.6, -7.8),
])
def test_inverse_transform(theta, tx, ty):
    """T · T⁻¹ should give the identity matrix."""
    T = homogeneous_transform_2d(theta, tx, ty)
    T_inv = inverse_transform_2d(T)
    product = compose_transforms(T, T_inv)
    np.testing.assert_allclose(product, np.eye(3), atol=TOL)


# ---- Test 5: Composition ---------------------------------------------------

def test_composition():
    """T_02 = T_01 · T_12 should equal the direct transform."""
    T_01 = homogeneous_transform_2d(np.pi / 4, 1.0, 0.0)
    T_12 = homogeneous_transform_2d(np.pi / 4, 0.0, 1.0)
    T_02 = compose_transforms(T_01, T_12)

    # Apply T_02 to a test point and compare with sequential application
    p = np.array([1.0, 1.0])
    p_via_compose = transform_point(T_02, p)

    # Sequential: first T_12, then T_01
    p_intermediate = transform_point(T_12, p)
    p_via_sequential = transform_point(T_01, p_intermediate)

    np.testing.assert_allclose(p_via_compose, p_via_sequential, atol=TOL)


# ---- Test 6: Transform preserves distances --------------------------------

def test_distance_preservation():
    """A rigid-body transform should preserve the distance between two points."""
    T = homogeneous_transform_2d(np.pi / 3, 2.0, -1.0)
    p1 = np.array([1.0, 2.0])
    p2 = np.array([4.0, 6.0])

    dist_before = np.linalg.norm(p2 - p1)

    p1_t = transform_point(T, p1)
    p2_t = transform_point(T, p2)
    dist_after = np.linalg.norm(p2_t - p1_t)

    assert abs(dist_before - dist_after) < TOL


# ---- Test 7: Rotation composition equals angle addition --------------------

def test_rotation_addition():
    """R(a) · R(b) should equal R(a + b)."""
    a, b = np.pi / 5, np.pi / 7
    R_ab = rotation_matrix_2d(a) @ rotation_matrix_2d(b)
    R_sum = rotation_matrix_2d(a + b)
    np.testing.assert_allclose(R_ab, R_sum, atol=TOL)
