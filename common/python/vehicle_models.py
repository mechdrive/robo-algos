"""2D kinematic vehicle models."""

from typing import Tuple

import numpy as np

try:
    from .transforms import angle_wrap
except ImportError:
    from transforms import angle_wrap


def bicycle_model(
    x: float,
    y: float,
    theta: float,
    v: float,
    delta: float,
    L: float,
    dt: float,
) -> Tuple[float, float, float]:
    """Advance the kinematic bicycle (Ackermann) model by one time step.

    Uses the rear-axle reference point with Euler integration:
        x_next = x + v * cos(theta) * dt
        y_next = y + v * sin(theta) * dt
        theta_next = wrap(theta + (v / L) * tan(delta) * dt)

    Args:
        x: Current x-position.
        y: Current y-position.
        theta: Current heading angle in radians.
        v: Linear velocity along the vehicle's forward axis.
        delta: Front-wheel steering angle in radians.
        L: Wheelbase (distance between front and rear axles).
        dt: Integration time step in seconds.

    Returns:
        Tuple of updated (x, y, theta) with theta wrapped to [-pi, pi].
    """
    x_next = float(x + v * np.cos(theta) * dt)
    y_next = float(y + v * np.sin(theta) * dt)
    theta_next = angle_wrap(theta + (v / L) * np.tan(delta) * dt)
    return x_next, y_next, theta_next


def differential_drive(
    x: float,
    y: float,
    theta: float,
    v: float,
    omega: float,
    dt: float,
) -> Tuple[float, float, float]:
    """Advance the differential-drive (unicycle) kinematic model by one time step.

    Uses Euler integration:
        x_next = x + v * cos(theta) * dt
        y_next = y + v * sin(theta) * dt
        theta_next = wrap(theta + omega * dt)

    Args:
        x: Current x-position.
        y: Current y-position.
        theta: Current heading angle in radians.
        v: Forward linear velocity.
        omega: Angular velocity in radians per second.
        dt: Integration time step in seconds.

    Returns:
        Tuple of updated (x, y, theta) with theta wrapped to [-pi, pi].
    """
    x_next = float(x + v * np.cos(theta) * dt)
    y_next = float(y + v * np.sin(theta) * dt)
    theta_next = angle_wrap(theta + omega * dt)
    return x_next, y_next, theta_next
