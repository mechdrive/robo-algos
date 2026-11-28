"""
Inverse Kinematics — 2-DOF Planar Arm (Analytical)
===================================================

Computes closed-form joint angles (q1, q2) for a planar 2R arm with link
lengths L1 and L2, given a desired end-effector position (x, y).

Two solutions (elbow-up and elbow-down) are returned when the target is
reachable.
"""

from __future__ import annotations

import math
from typing import Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Core functions
# ---------------------------------------------------------------------------

def is_reachable(x: float, y: float, L1: float = 1.0, L2: float = 1.0) -> bool:
    """Return True if (x, y) lies within the workspace annulus."""
    r = math.hypot(x, y)
    return abs(L1 - L2) - 1e-9 <= r <= L1 + L2 + 1e-9


def inverse_kinematics(
    x: float,
    y: float,
    L1: float = 1.0,
    L2: float = 1.0,
) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    """Analytical IK for a 2-DOF planar arm.

    Parameters
    ----------
    x, y : float
        Target end-effector position.
    L1, L2 : float
        Link lengths (must be positive).

    Returns
    -------
    (q1_up, q2_up), (q1_down, q2_down) : tuple of tuples
        Joint angles in radians for elbow-up and elbow-down solutions.

    Raises
    ------
    ValueError
        If the target is unreachable.
    """
    if L1 <= 0 or L2 <= 0:
        raise ValueError(f"Link lengths must be positive, got L1={L1}, L2={L2}")

    r_sq = x * x + y * y
    r = math.sqrt(r_sq)

    if r < abs(L1 - L2) - 1e-9 or r > L1 + L2 + 1e-9:
        raise ValueError(
            f"Target ({x:.4f}, {y:.4f}) is unreachable. "
            f"Distance {r:.4f} not in [{abs(L1-L2):.4f}, {L1+L2:.4f}]"
        )

    # --- Solve for q2 ---
    cos_q2 = (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    # Clamp for numerical safety
    cos_q2 = max(-1.0, min(1.0, cos_q2))
    sin_q2 = math.sqrt(1.0 - cos_q2 * cos_q2)

    # Elbow-up: positive sin(q2)
    q2_up = math.atan2(sin_q2, cos_q2)
    q1_up = math.atan2(y, x) - math.atan2(
        L2 * sin_q2, L1 + L2 * cos_q2
    )

    # Elbow-down: negative sin(q2)
    q2_down = math.atan2(-sin_q2, cos_q2)
    q1_down = math.atan2(y, x) - math.atan2(
        L2 * (-sin_q2), L1 + L2 * cos_q2
    )

    return (q1_up, q2_up), (q1_down, q2_down)


def forward_kinematics(
    q1: float, q2: float, L1: float = 1.0, L2: float = 1.0
) -> Tuple[float, float]:
    """FK helper — returns end-effector (x, y)."""
    x = L1 * math.cos(q1) + L2 * math.cos(q1 + q2)
    y = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    return x, y


# ---------------------------------------------------------------------------
# Visualisation / Animation
# ---------------------------------------------------------------------------

def _animate(save_gif: str | None = None, show: bool = True) -> None:
    """Matplotlib animation showing both arm configurations tracking a circle."""
    import matplotlib.animation as animation
    import matplotlib.pyplot as plt

    L1, L2 = 1.0, 0.8
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_aspect("equal")
    ax.set_xlim(-2.2, 2.2)
    ax.set_ylim(-2.2, 2.2)
    ax.set_title("2-DOF IK: Elbow-Up (blue) & Elbow-Down (red)")
    ax.grid(True, alpha=0.3)

    # Workspace boundary
    theta_ws = np.linspace(0, 2 * np.pi, 200)
    ax.plot((L1 + L2) * np.cos(theta_ws), (L1 + L2) * np.sin(theta_ws),
            "k--", alpha=0.2, label="Outer workspace")
    if abs(L1 - L2) > 1e-6:
        ax.plot(abs(L1 - L2) * np.cos(theta_ws),
                abs(L1 - L2) * np.sin(theta_ws),
                "k:", alpha=0.2, label="Inner workspace")

    (line_up,) = ax.plot([], [], "o-", color="steelblue", lw=2.5,
                         markersize=6, label="Elbow-up")
    (line_down,) = ax.plot([], [], "o-", color="indianred", lw=2.5,
                           markersize=6, label="Elbow-down")
    (target_dot,) = ax.plot([], [], "k*", markersize=12)
    trail, = ax.plot([], [], "k-", alpha=0.15, lw=0.8)

    ax.legend(loc="upper left")

    trail_x: list[float] = []
    trail_y: list[float] = []

    def _arm_points(q1: float, q2: float) -> Tuple[list, list]:
        """Return ([x0, x1, x2], [y0, y1, y2]) for plotting."""
        ex = L1 * math.cos(q1)
        ey = L1 * math.sin(q1)
        tx = ex + L2 * math.cos(q1 + q2)
        ty = ey + L2 * math.sin(q1 + q2)
        return [0, ex, tx], [0, ey, ty]

    num_frames = 200
    angles = np.linspace(0, 2 * np.pi, num_frames, endpoint=False)
    radius = 0.9 * (L1 + L2)  # stay inside workspace

    def init():
        line_up.set_data([], [])
        line_down.set_data([], [])
        target_dot.set_data([], [])
        trail.set_data([], [])
        return line_up, line_down, target_dot, trail

    def update(frame):
        t = angles[frame]
        tx = radius * math.cos(t)
        ty = radius * math.sin(t)

        trail_x.append(tx)
        trail_y.append(ty)

        (q1_u, q2_u), (q1_d, q2_d) = inverse_kinematics(tx, ty, L1, L2)

        xu, yu = _arm_points(q1_u, q2_u)
        xd, yd = _arm_points(q1_d, q2_d)

        line_up.set_data(xu, yu)
        line_down.set_data(xd, yd)
        target_dot.set_data([tx], [ty])
        trail.set_data(trail_x, trail_y)

        return line_up, line_down, target_dot, trail

    ani = animation.FuncAnimation(
        fig, update, frames=num_frames, init_func=init,
        interval=50, blit=True, repeat=True,
    )
    plt.tight_layout()
    if save_gif:
        ani.save(save_gif, writer=animation.PillowWriter(fps=20))
    if show:
        plt.show()
    else:
        plt.close(fig)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="2-DOF Inverse Kinematics Demo")
    parser.add_argument("--save-gif", type=str, default=None, help="Save animation GIF path")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive window")
    args = parser.parse_args()

    # Quick demo
    L1, L2 = 1.0, 0.8
    target = (1.2, 0.6)
    print(f"Target: {target}")
    print(f"Reachable: {is_reachable(*target, L1, L2)}")

    (q1_u, q2_u), (q1_d, q2_d) = inverse_kinematics(*target, L1, L2)
    print(f"\nElbow-up:   q1={math.degrees(q1_u):+.2f}°  q2={math.degrees(q2_u):+.2f}°")
    print(f"  FK check: {forward_kinematics(q1_u, q2_u, L1, L2)}")
    print(f"Elbow-down: q1={math.degrees(q1_d):+.2f}°  q2={math.degrees(q2_d):+.2f}°")
    print(f"  FK check: {forward_kinematics(q1_d, q2_d, L1, L2)}")

    # Launch animation
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
