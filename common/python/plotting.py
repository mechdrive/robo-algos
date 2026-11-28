"""Matplotlib plotting and animation helpers for 2D robotics visualizations."""

from typing import Any, Callable, Iterable, Tuple

from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.patches import FancyArrow, Polygon
import matplotlib.pyplot as plt
import numpy as np


def setup_plot(
    title: str,
    xlabel: str,
    ylabel: str,
    equal_aspect: bool = True,
) -> Tuple[Figure, Axes]:
    """Create and configure a matplotlib figure and axes with a grid.

    Args:
        title: Plot title.
        xlabel: Label for the x-axis.
        ylabel: Label for the y-axis.
        equal_aspect: Whether to enforce equal scaling on both axes.

    Returns:
        Tuple of (fig, ax).
    """
    fig, ax = plt.subplots()
    ax.set_title(title)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.grid(True, linestyle="--", alpha=0.5)
    if equal_aspect:
        ax.set_aspect("equal", adjustable="box")
    return fig, ax


def draw_arrow(
    ax: Axes,
    x: float,
    y: float,
    theta: float,
    length: float = 0.3,
    color: str = "r",
) -> FancyArrow:
    """Draw a directional arrow starting at (x, y) pointing along theta.

    Args:
        ax: Target matplotlib Axes.
        x: Starting x-coordinate.
        y: Starting y-coordinate.
        theta: Direction angle in radians.
        length: Arrow length.
        color: Arrow face and edge color.

    Returns:
        The created FancyArrow patch.
    """
    dx = length * float(np.cos(theta))
    dy = length * float(np.sin(theta))
    return ax.arrow(
        x,
        y,
        dx,
        dy,
        head_width=0.2 * length,
        head_length=0.25 * length,
        fc=color,
        ec=color,
        length_includes_head=True,
    )


def draw_robot(
    ax: Axes,
    x: float,
    y: float,
    theta: float,
    radius: float = 0.2,
) -> Polygon:
    """Draw a simple triangular robot centered at (x, y) oriented along theta.

    Args:
        ax: Target matplotlib Axes.
        x: Robot x-coordinate.
        y: Robot y-coordinate.
        theta: Robot heading angle in radians.
        radius: Characteristic radius from center to the front vertex.

    Returns:
        The created Polygon patch representing the robot.
    """
    # Local triangle vertices: front tip and two rear corners
    local_vertices = np.array(
        [
            [radius, 0.0],
            [-0.7 * radius, 0.6 * radius],
            [-0.7 * radius, -0.6 * radius],
        ],
        dtype=float,
    )
    c = float(np.cos(theta))
    s = float(np.sin(theta))
    rot = np.array([[c, -s], [s, c]], dtype=float)
    world_vertices = (local_vertices @ rot.T) + np.array([x, y], dtype=float)

    patch = Polygon(
        world_vertices,
        closed=True,
        facecolor="tab:blue",
        edgecolor="black",
        alpha=0.8,
    )
    ax.add_patch(patch)
    return patch


def save_animation_gif(
    fig: Figure,
    update_func: Callable[[Any], Any],
    frames: Iterable[Any] | int,
    filename: str,
    interval: int = 50,
) -> None:
    """Create a matplotlib FuncAnimation and save it as a GIF file.

    Args:
        fig: Matplotlib Figure to animate.
        update_func: Callable invoked for each frame.
        frames: Frame sequence or count passed to FuncAnimation.
        filename: Output GIF file path.
        interval: Delay between frames in milliseconds.
    """
    anim = FuncAnimation(fig, update_func, frames=frames, interval=interval)
    fps = max(1.0, 1000.0 / float(interval))
    anim.save(filename, writer=PillowWriter(fps=fps))
