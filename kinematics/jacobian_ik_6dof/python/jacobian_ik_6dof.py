"""6-DOF Jacobian Damped Least Squares Inverse Kinematics with 3D animation."""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import List, Optional, Sequence, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "dh_parameters" / "python"))

from dh_parameters import forward_kinematics_dh, six_dof_puma_table  # noqa: E402


def compute_geometric_jacobian(q: Sequence[float]) -> Tuple[np.ndarray, List[np.ndarray]]:
    """Compute the 6x6 geometric Jacobian and cumulative transforms for the 6-DOF arm."""
    frames = forward_kinematics_dh(six_dof_puma_table(q))
    p_e = frames[-1][:3, 3]
    J = np.zeros((6, 6), dtype=float)
    for i in range(6):
        T_prev = frames[i]
        z_prev = T_prev[:3, 2]
        p_prev = T_prev[:3, 3]
        J[:3, i] = np.cross(z_prev, p_e - p_prev)
        J[3:, i] = z_prev
    return J, frames


def pose_error(T_current: np.ndarray, T_target: np.ndarray) -> np.ndarray:
    """Compute 6D [position_err; orientation_err] vector from current to target pose."""
    ep = T_target[:3, 3] - T_current[:3, 3]
    Rc = T_current[:3, :3]
    Rd = T_target[:3, :3]
    eo = 0.5 * (
        np.cross(Rc[:, 0], Rd[:, 0])
        + np.cross(Rc[:, 1], Rd[:, 1])
        + np.cross(Rc[:, 2], Rd[:, 2])
    )
    return np.concatenate([ep, eo])


def jacobian_ik_6dof(
    T_target: np.ndarray,
    q_init: Optional[Sequence[float]] = None,
    damping: float = 0.05,
    max_iter: int = 200,
    tol: float = 1e-4,
    step_scale: float = 0.8,
) -> Tuple[np.ndarray, bool, int, float]:
    """Solve 6-DOF IK using Damped Least Squares (Levenberg-Marquardt).

    Returns:
        (q_sol, converged, iterations, final_error_norm)
    """
    q = np.zeros(6, dtype=float) if q_init is None else np.array(q_init, dtype=float).copy()
    lam2_I = (damping * damping) * np.eye(6, dtype=float)

    err_norm = float("inf")
    for it in range(1, max_iter + 1):
        J, frames = compute_geometric_jacobian(q)
        err = pose_error(frames[-1], T_target)
        err_norm = float(np.linalg.norm(err))
        if err_norm < tol:
            return q, True, it, err_norm

        dq = J.T @ np.linalg.solve(J @ J.T + lam2_I, err)
        q = q + step_scale * dq
        # Wrap angles to [-pi, pi]
        q = (q + np.pi) % (2.0 * np.pi) - np.pi

    return q, err_norm < tol, max_iter, err_norm


def _animate(save_gif: Optional[str] = None, show: bool = True) -> None:
    """3D animation of the 6-DOF arm tracking a tilted 3D circular trajectory."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    import matplotlib.pyplot as plt

    n_frames = 60
    q_seed = np.array([0.2, 0.5, -0.4, 0.1, 0.5, 0.0], dtype=float)
    T_base = forward_kinematics_dh(six_dof_puma_table(q_seed))[-1]

    solutions: List[np.ndarray] = []
    targets_xyz: List[np.ndarray] = []
    q_cur = q_seed.copy()

    for k in range(n_frames):
        ang = 2.0 * math.pi * (k / n_frames)
        T_tgt = T_base.copy()
        T_tgt[0, 3] = 0.38 + 0.12 * math.cos(ang)
        T_tgt[1, 3] = 0.14 * math.sin(ang)
        T_tgt[2, 3] = 0.50 + 0.08 * math.sin(ang)
        q_cur, _, _, _ = jacobian_ik_6dof(T_tgt, q_init=q_cur, damping=0.05, max_iter=80, tol=1e-4)
        frames_t = forward_kinematics_dh(six_dof_puma_table(q_cur))
        solutions.append(np.array([T[:3, 3] for T in frames_t]))
        targets_xyz.append(T_tgt[:3, 3].copy())

    t_arr = np.array(targets_xyz)
    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.set_xlim(-0.2, 0.7)
    ax.set_ylim(-0.4, 0.4)
    ax.set_zlim(0.0, 1.0)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.set_title("6-DOF Jacobian DLS Inverse Kinematics (3D)")

    ax.plot(t_arr[:, 0], t_arr[:, 1], t_arr[:, 2], "r--", lw=1.2, alpha=0.6, label="Target path")
    (arm_line,) = ax.plot([], [], [], "o-", color="royalblue", lw=3.0, markersize=6, label="6-DOF Arm")
    (tgt_dot,) = ax.plot([], [], [], "r*", markersize=11, label="Target")
    ax.legend(loc="upper left", fontsize=8.5)

    def update(k: int):
        pts = solutions[k]
        arm_line.set_data(pts[:, 0], pts[:, 1])
        arm_line.set_3d_properties(pts[:, 2])
        tgt_dot.set_data([t_arr[k, 0]], [t_arr[k, 1]])
        tgt_dot.set_3d_properties([t_arr[k, 2]])
        return arm_line, tgt_dot

    anim = FuncAnimation(fig, update, frames=n_frames, interval=70, blit=False)
    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=PillowWriter(fps=15))
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="6-DOF Jacobian IK Demo")
    parser.add_argument("--save-gif", type=str, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    q_true = np.array([0.4, 0.6, -0.5, 0.3, 0.7, -0.2])
    T_tgt = forward_kinematics_dh(six_dof_puma_table(q_true))[-1]
    q_sol, ok, iters, err = jacobian_ik_6dof(T_tgt, q_init=[0.1, 0.3, -0.2, 0.0, 0.4, 0.0])
    print(f"6-DOF IK: converged={ok}, iters={iters}, err={err:.6e}")

    if not args.no_show or args.save_gif:
        _animate(save_gif=args.save_gif, show=not args.no_show)
