"""
transforms_2d.py — 2D rigid-body transforms from scratch.

Provides:
    - rotation_matrix_2d(theta)
    - homogeneous_transform_2d(theta, tx, ty)
    - inverse_transform_2d(T)
    - compose_transforms(T1, T2)

Run directly for a matplotlib animation of a moving / rotating frame.
"""

import numpy as np


# ---------------------------------------------------------------------------
# Core transform functions
# ---------------------------------------------------------------------------

def rotation_matrix_2d(theta: float) -> np.ndarray:
    """Return the 2×2 rotation matrix for angle *theta* (radians).

    R(θ) = [[cos θ, -sin θ],
            [sin θ,  cos θ]]
    """
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s],
                     [s,  c]])


def homogeneous_transform_2d(theta: float, tx: float, ty: float) -> np.ndarray:
    """Return the 3×3 homogeneous transform for rotation *theta* and
    translation (*tx*, *ty*).

    T = [[cos θ, -sin θ, tx],
         [sin θ,  cos θ, ty],
         [  0  ,    0  ,  1]]
    """
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, tx],
                     [s,  c, ty],
                     [0,  0,  1]])


def inverse_transform_2d(T: np.ndarray) -> np.ndarray:
    """Efficiently invert a 3×3 homogeneous transform.

    T⁻¹ = [[Rᵀ, -Rᵀ t],
            [0 0,    1 ]]
    """
    R = T[:2, :2]
    t = T[:2, 2]
    R_T = R.T
    T_inv = np.eye(3)
    T_inv[:2, :2] = R_T
    T_inv[:2, 2] = -R_T @ t
    return T_inv


def compose_transforms(T1: np.ndarray, T2: np.ndarray) -> np.ndarray:
    """Compose two transforms: T_result = T1 · T2."""
    return T1 @ T2


# ---------------------------------------------------------------------------
# Helper: transform a 2D point using a 3×3 homogeneous transform
# ---------------------------------------------------------------------------

def transform_point(T: np.ndarray, point: np.ndarray) -> np.ndarray:
    """Apply transform *T* to a 2D *point* and return the transformed 2D point."""
    p_hom = np.array([point[0], point[1], 1.0])
    p_out = T @ p_hom
    return p_out[:2]


# ---------------------------------------------------------------------------
# Matplotlib animation (runs when executed directly)
# ---------------------------------------------------------------------------

def _animate(save_gif: str | None = None, show: bool = True) -> None:
    """Show (and optionally save) an animated world and body coordinate frame."""
    import matplotlib.animation as animation
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_xlim(-3, 5)
    ax.set_ylim(-3, 5)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("2D Homogeneous Transform — Animated Frame")

    # Draw the fixed world frame at the origin
    axis_len = 0.8
    ax.arrow(0, 0, axis_len, 0, head_width=0.08, color="red",   linewidth=2)
    ax.arrow(0, 0, 0, axis_len, head_width=0.08, color="green", linewidth=2)
    ax.text(axis_len + 0.1, -0.15, "X₀", color="red",   fontsize=12)
    ax.text(-0.2, axis_len + 0.1, "Y₀", color="green", fontsize=12)

    # Animated body-frame arrows (will be updated each frame)
    body_x = ax.annotate("", xy=(0, 0), xytext=(0, 0),
                          arrowprops=dict(arrowstyle="->", color="blue", lw=2))
    body_y = ax.annotate("", xy=(0, 0), xytext=(0, 0),
                          arrowprops=dict(arrowstyle="->", color="orange", lw=2))
    label_x = ax.text(0, 0, "X₁", color="blue",   fontsize=11)
    label_y = ax.text(0, 0, "Y₁", color="orange", fontsize=11)
    info_text = ax.text(-2.8, 4.5, "", fontsize=9, family="monospace")

    # Trajectory trail
    trail_x, trail_y = [], []
    trail_line, = ax.plot([], [], "b--", alpha=0.3, linewidth=1)

    num_frames = 200

    def update(i):
        # Parameterise a curved trajectory
        t_param = i / num_frames * 2 * np.pi
        tx = 2.0 + 1.5 * np.cos(t_param)
        ty = 1.5 + 1.5 * np.sin(t_param)
        theta = t_param * 1.5  # rotate 1.5× as fast as orbit

        T = homogeneous_transform_2d(theta, tx, ty)
        origin = T[:2, 2]

        # Axis end-points in the world frame
        x_end = transform_point(T, np.array([axis_len, 0.0]))
        y_end = transform_point(T, np.array([0.0, axis_len]))

        # Update arrows
        body_x.xy = (x_end[0], x_end[1])
        body_x.xyann = (origin[0], origin[1])  # type: ignore[attr-defined]
        body_y.xy = (y_end[0], y_end[1])
        body_y.xyann = (origin[0], origin[1])  # type: ignore[attr-defined]

        # Update labels
        label_x.set_position((x_end[0] + 0.05, x_end[1] + 0.05))
        label_y.set_position((y_end[0] + 0.05, y_end[1] + 0.05))

        # Trajectory trail
        trail_x.append(origin[0])
        trail_y.append(origin[1])
        trail_line.set_data(trail_x, trail_y)

        # Info text
        info_text.set_text(
            f"θ = {np.degrees(theta):6.1f}°\n"
            f"tx = {tx:5.2f}  ty = {ty:5.2f}"
        )

        return body_x, body_y, label_x, label_y, trail_line, info_text

    anim = animation.FuncAnimation(
        fig, update, frames=num_frames, interval=40, blit=False
    )

    plt.tight_layout()
    if save_gif:
        anim.save(save_gif, writer=animation.PillowWriter(fps=25))
    if show:
        plt.show()
    else:
        plt.close(fig)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="2D Homogeneous Transforms Demo")
    parser.add_argument("--save-gif", type=str, default=None, help="Save animation GIF path")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive window")
    args = parser.parse_args()

    print("=== 2D Transforms Demo ===\n")

    # Example: rotate 45° and translate (1, 2)
    theta = np.pi / 4
    T = homogeneous_transform_2d(theta, 1.0, 2.0)
    print(f"T (θ=45°, tx=1, ty=2):\n{T}\n")

    T_inv = inverse_transform_2d(T)
    print(f"T⁻¹:\n{T_inv}\n")

    identity_check = compose_transforms(T, T_inv)
    print(f"T · T⁻¹ (should be I):\n{np.round(identity_check, 10)}\n")

    # Transform a point
    p = np.array([1.0, 0.0])
    p_transformed = transform_point(T, p)
    print(f"Point {p} → {p_transformed}\n")

    # Launch animation
    if not args.no_show or args.save_gif:
        print("Running matplotlib animation …")
        _animate(save_gif=args.save_gif, show=not args.no_show)
