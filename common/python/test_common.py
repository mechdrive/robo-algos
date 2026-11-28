"""Unit tests for common Python utilities (transforms, vehicle_models, plotting)."""

import math
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from plotting import draw_arrow, draw_robot, save_animation_gif, setup_plot
from grid_map import GridMap
from transforms import (
    angle_wrap,
    deg2rad,
    homogeneous_transform_2d,
    rad2deg,
    rotation_matrix_2d,
)
from vehicle_models import bicycle_model, differential_drive

TOL = 1e-10


def test_rotation_matrix_2d_quarter_turn() -> None:
    """R(pi/2) rotates (1, 0) to (0, 1)."""
    rot = rotation_matrix_2d(math.pi / 2.0)
    vec = rot @ np.array([1.0, 0.0])
    np.testing.assert_allclose(vec, np.array([0.0, 1.0]), atol=TOL)


def test_homogeneous_transform_2d_structure() -> None:
    """Homogeneous transform embeds rotation and translation in SE(2)."""
    tf = homogeneous_transform_2d(2.0, -3.0, math.pi / 2.0)
    assert tf.shape == (3, 3)
    p_out = tf @ np.array([1.0, 0.0, 1.0])
    np.testing.assert_allclose(p_out, np.array([2.0, -2.0, 1.0]), atol=TOL)


@pytest.mark.parametrize(
    "raw, expected",
    [
        (0.0, 0.0),
        (3.0 * math.pi, -math.pi),
        (-3.0 * math.pi, -math.pi),
        (2.5 * math.pi, 0.5 * math.pi),
        (-1.5 * math.pi, 0.5 * math.pi),
    ],
)
def test_angle_wrap(raw: float, expected: float) -> None:
    """Angles wrap cleanly into [-pi, pi]."""
    wrapped = angle_wrap(raw)
    assert -math.pi <= wrapped <= math.pi
    assert math.isclose(wrapped, expected, abs_tol=TOL)


def test_deg_rad_round_trip() -> None:
    """deg2rad and rad2deg are exact inverses."""
    for deg in (-180.0, -45.0, 0.0, 90.0, 135.0):
        assert math.isclose(rad2deg(deg2rad(deg)), deg, abs_tol=TOL)


def test_differential_drive_straight_and_turn() -> None:
    """Differential drive integrates linear and angular motion."""
    x, y, theta = differential_drive(0.0, 0.0, 0.0, v=2.0, omega=0.0, dt=0.5)
    assert math.isclose(x, 1.0, abs_tol=TOL)
    assert math.isclose(y, 0.0, abs_tol=TOL)
    assert math.isclose(theta, 0.0, abs_tol=TOL)

    _, _, theta2 = differential_drive(0.0, 0.0, 0.0, v=0.0, omega=math.pi, dt=0.5)
    assert math.isclose(theta2, math.pi / 2.0, abs_tol=TOL)


def test_bicycle_model_straight_and_steer() -> None:
    """Bicycle model moves forward when delta=0 and turns when delta!=0."""
    x, y, theta = bicycle_model(0.0, 0.0, 0.0, v=1.0, delta=0.0, L=2.0, dt=1.0)
    assert math.isclose(x, 1.0, abs_tol=TOL)
    assert math.isclose(y, 0.0, abs_tol=TOL)
    assert math.isclose(theta, 0.0, abs_tol=TOL)

    _, _, theta2 = bicycle_model(
        0.0, 0.0, 0.0, v=1.0, delta=math.pi / 4.0, L=2.0, dt=0.1
    )
    assert theta2 > 0.0


def test_plotting_helpers_headless(tmp_path: Path) -> None:
    """Plotting helpers create figures, patches, and GIFs in headless mode."""
    fig, ax = setup_plot("Test Plot", "x (m)", "y (m)")
    arrow = draw_arrow(ax, 0.0, 0.0, 0.5)
    robot = draw_robot(ax, 1.0, 1.0, 0.0)
    assert arrow is not None
    assert robot is not None

    gif_path = tmp_path / "test.gif"
    save_animation_gif(fig, lambda frame: [], frames=2, filename=str(gif_path))
    assert gif_path.exists()
    assert gif_path.stat().st_size > 0
    plt.close(fig)


def test_grid_map_operations() -> None:
    """GridMap validates bounds, obstacles, coordinate conversions, and neighbors."""
    gm = GridMap(10, 8, resolution=0.5)
    assert gm.in_bounds(0, 0)
    assert not gm.in_bounds(10, 0)
    assert gm.is_free(2, 2)

    gm.set_obstacle(1, 0)
    assert not gm.is_free(1, 0)
    assert gm.world_to_grid(0.6, 1.1) == (1, 2)
    wx, wy = gm.grid_to_world(1, 2)
    assert math.isclose(wx, 0.75, abs_tol=TOL)
    assert math.isclose(wy, 1.25, abs_tol=TOL)

    # Diagonal (1, 1) from (0, 0) blocked when (1, 0) is an obstacle if (0, 1) is free?
    # Corner-cutting prevention requires both (1,0) and (0,1) free for diagonal (1,1).
    nbrs = [(nx, ny) for nx, ny, _ in gm.neighbors(0, 0, allow_diagonal=True)]
    assert (0, 1) in nbrs
    assert (1, 0) not in nbrs
    assert (1, 1) not in nbrs

