"""Standard Denavit-Hartenberg (DH) forward kinematics for serial manipulators."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class DHRow:
    """Single row of a standard DH table (lengths in m, angles in rad)."""

    a: float
    alpha: float
    d: float
    theta: float


def dh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    """Return the 4x4 standard DH homogeneous transformation matrix."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def forward_kinematics_dh(dh_table: Sequence[DHRow]) -> List[np.ndarray]:
    """Compute cumulative 4x4 frame poses [T_00, T_01, ..., T_0n]."""
    frames: List[np.ndarray] = [np.eye(4, dtype=float)]
    t_cur = np.eye(4, dtype=float)
    for row in dh_table:
        t_cur = t_cur @ dh_transform(row.a, row.alpha, row.d, row.theta)
        frames.append(t_cur.copy())
    return frames


def six_dof_puma_table(q: Sequence[float]) -> List[DHRow]:
    """Return a standard 6-DOF anthropomorphic arm DH table for joint angles q (6,)."""
    if len(q) != 6:
        raise ValueError("Expected 6 joint angles.")
    return [
        DHRow(a=0.0, alpha=math.pi / 2.0, d=0.40, theta=float(q[0])),
        DHRow(a=0.45, alpha=0.0, d=0.0, theta=float(q[1])),
        DHRow(a=0.05, alpha=math.pi / 2.0, d=0.0, theta=float(q[2])),
        DHRow(a=0.0, alpha=-math.pi / 2.0, d=0.40, theta=float(q[3])),
        DHRow(a=0.0, alpha=math.pi / 2.0, d=0.0, theta=float(q[4])),
        DHRow(a=0.0, alpha=0.0, d=0.12, theta=float(q[5])),
    ]


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """3D matplotlib animation of a 6-DOF serial arm driven by DH transforms."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.set_xlim(-0.8, 0.8)
    ax.set_ylim(-0.8, 0.8)
    ax.set_zlim(0.0, 1.2)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.set_title("DH Parameters — 6-DOF Serial Arm")

    (arm_line,) = ax.plot([], [], [], "o-", color="royalblue", lw=3.0, markersize=6)
    (trace_line,) = ax.plot([], [], [], "-", color="tomato", lw=1.2, alpha=0.7)
    trace_pts: List[np.ndarray] = []

    n_frames = 80

    def update(frame: int):
        t = 2.0 * math.pi * (frame / n_frames)
        q = [
            0.9 * math.sin(t),
            0.6 + 0.3 * math.cos(t),
            -0.5 + 0.35 * math.sin(2.0 * t),
            0.5 * math.cos(t),
            0.6 * math.sin(t),
            t,
        ]
        frames_t = forward_kinematics_dh(six_dof_puma_table(q))
        pts = np.array([T[:3, 3] for T in frames_t])
        arm_line.set_data(pts[:, 0], pts[:, 1])
        arm_line.set_3d_properties(pts[:, 2])

        trace_pts.append(pts[-1])
        tarr = np.array(trace_pts)
        trace_line.set_data(tarr[:, 0], tarr[:, 1])
        trace_line.set_3d_properties(tarr[:, 2])
        return arm_line, trace_line

    anim = FuncAnimation(fig, update, frames=n_frames, interval=55, blit=False)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=18))
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="DH Parameters Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    q0 = [0.3, 0.5, -0.4, 0.2, 0.5, 0.1]
    ee = forward_kinematics_dh(six_dof_puma_table(q0))[-1]
    print("6-DOF End-Effector Pose:\n", np.round(ee, 4))
    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
