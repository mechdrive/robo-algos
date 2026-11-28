"""Tests for pybind11 C++ extension (gracefully validates layout if not compiled)."""

import importlib
from pathlib import Path


def test_bindings_source_and_optional_module() -> None:
    """Verify bindings sources exist, and test compiled _rfs_cpp if present."""
    bindings_dir = Path(__file__).resolve().parent
    assert (bindings_dir / "rfs_bindings.cpp").is_file()
    assert (bindings_dir / "CMakeLists.txt").is_file()

    try:
        mod = importlib.import_module("_rfs_cpp")
    except ImportError:
        # C++ extension not built in this pure-Python environment
        return

    import numpy as np

    R = mod.rotation_matrix_2d(0.0)
    np.testing.assert_allclose(R, np.eye(2), atol=1e-10)
    pts = mod.forward_kinematics_2dof(0.0, 0.0, 1.0, 1.0)
    assert abs(pts.end_effector.x - 2.0) < 1e-9
