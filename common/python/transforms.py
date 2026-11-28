"""2D transformation and angle utility functions."""

import numpy as np


def rotation_matrix_2d(theta: float) -> np.ndarray:
    """Return the 2x2 rotation matrix for a counterclockwise rotation by theta.

    Args:
        theta: Rotation angle in radians.

    Returns:
        2x2 rotation matrix as a numpy.ndarray.
    """
    c = float(np.cos(theta))
    s = float(np.sin(theta))
    return np.array([[c, -s], [s, c]], dtype=float)


def homogeneous_transform_2d(x: float, y: float, theta: float) -> np.ndarray:
    """Return the 3x3 2D homogeneous transformation matrix in SE(2).

    Args:
        x: Translation along the x-axis.
        y: Translation along the y-axis.
        theta: Rotation angle in radians.

    Returns:
        3x3 homogeneous transformation matrix as a numpy.ndarray.
    """
    c = float(np.cos(theta))
    s = float(np.sin(theta))
    return np.array(
        [
            [c, -s, float(x)],
            [s, c, float(y)],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def angle_wrap(angle: float) -> float:
    """Wrap an angle in radians to the interval [-pi, pi].

    Args:
        angle: Input angle in radians.

    Returns:
        Equivalent angle wrapped to [-pi, pi].
    """
    wrapped = (float(angle) + np.pi) % (2.0 * np.pi) - np.pi
    return float(wrapped)


def deg2rad(deg: float) -> float:
    """Convert an angle from degrees to radians.

    Args:
        deg: Angle in degrees.

    Returns:
        Angle in radians.
    """
    return float(np.deg2rad(deg))


def rad2deg(rad: float) -> float:
    """Convert an angle from radians to degrees.

    Args:
        rad: Angle in radians.

    Returns:
        Angle in degrees.
    """
    return float(np.rad2deg(rad))
