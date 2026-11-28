"""
Forward Kinematics for a 2-DOF Planar Robot Arm
================================================

Computes the joint and end-effector positions given joint angles and link
lengths, and provides an animated matplotlib demo.
"""

from __future__ import annotations

import math
from typing import Tuple

import numpy as np


# ---------------------------------------------------------------------------
# Core kinematics
# ---------------------------------------------------------------------------

def forward_kinematics(
    q1: float,
    q2: float,
    L1: float = 1.0,
    L2: float = 1.0,
) -> dict:
    """Compute the forward kinematics of a 2-DOF planar arm.

    Parameters
    ----------
    q1 : float
        Joint-1 angle in **radians** (measured from the x-axis).
    q2 : float
        Joint-2 angle in **radians** (measured from link 1).
    L1 : float
        Length of link 1.
    L2 : float
        Length of link 2.

    Returns
    -------
    dict
        ``base``          – (0.0, 0.0)
        ``joint1``        – (x1, y1) end of link 1
        ``end_effector``  – (xe, ye) tip of link 2
    """
    x1 = L1 * math.cos(q1)
    y1 = L1 * math.sin(q1)

    xe = x1 + L2 * math.cos(q1 + q2)
    ye = y1 + L2 * math.sin(q1 + q2)

    return {
        "base": (0.0, 0.0),
        "joint1": (x1, y1),
        "end_effector": (xe, ye),
    }


def get_arm_points(
    q1: float,
    q2: float,
    L1: float = 1.0,
    L2: float = 1.0,
) -> Tuple[list, list]:
    """Return (xs, ys) lists for the three key points (base → joint1 → EE).

    Convenient for plotting the arm as a polyline.
    """
    fk = forward_kinematics(q1, q2, L1, L2)
    xs = [fk["base"][0], fk["joint1"][0], fk["end_effector"][0]]
    ys = [fk["base"][1], fk["joint1"][1], fk["end_effector"][1]]
    return xs, ys


# ---------------------------------------------------------------------------
# Animated demo
# ---------------------------------------------------------------------------

def _run_animation(save_gif: str | None = None, show: bool = True) -> None:
    """Launch (and optionally save) a matplotlib animation of the arm."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    L1, L2 = 1.0, 0.75
    total_frames = 200

    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_aspect("equal")
    limit = (L1 + L2) * 1.2
    ax.set_xlim(-limit, limit)
    ax.set_ylim(-limit, limit)
    ax.set_title("2-DOF Planar Arm — Forward Kinematics")
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.grid(True, alpha=0.3)

    # Draw workspace boundary
    theta = np.linspace(0, 2 * np.pi, 300)
    ax.plot((L1 + L2) * np.cos(theta), (L1 + L2) * np.sin(theta),
            "k--", lw=0.5, label="Outer workspace")
    ax.plot(abs(L1 - L2) * np.cos(theta), abs(L1 - L2) * np.sin(theta),
            "k:", lw=0.5, label="Inner workspace")

    (arm_line,) = ax.plot([], [], "o-", color="royalblue", lw=3,
                          markersize=8, zorder=5)
    (trace_line,) = ax.plot([], [], "-", color="tomato", lw=1, alpha=0.6)

    trace_x: list[float] = []
    trace_y: list[float] = []

    def _update(frame: int):
        t = frame / total_frames
        q1 = 2 * np.pi * t
        q2 = 4 * np.pi * t  # q2 sweeps twice as fast

        xs, ys = get_arm_points(q1, q2, L1, L2)
        arm_line.set_data(xs, ys)

        trace_x.append(xs[-1])
        trace_y.append(ys[-1])
        trace_line.set_data(trace_x, trace_y)
        return arm_line, trace_line

    anim = FuncAnimation(fig, _update, frames=total_frames, interval=30, blit=True)
    ax.legend(loc="upper left", fontsize=8)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=30))
    if show:
        plt.show()
    else:
        plt.close(fig)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="2-DOF Forward Kinematics Demo")
    parser.add_argument("--save-gif", type=str, default=None, help="Save animation GIF path")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive window")
    args = parser.parse_args()

    # Quick sanity print
    result = forward_kinematics(math.radians(45), math.radians(30))
    print("FK(q1=45°, q2=30°):")
    for name, pos in result.items():
        print(f"  {name:14s} -> ({pos[0]:+.4f}, {pos[1]:+.4f})")

    # Launch animation
    if not args.no_show or args.save_gif:
        _run_animation(save_gif=args.save_gif, show=not args.no_show)
