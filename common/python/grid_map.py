"""2D Occupancy Grid Map utility for path planning algorithms."""

from __future__ import annotations

from typing import Iterable, List, Tuple

import numpy as np


class GridMap:
    """2D binary occupancy grid (0 = free, 1 = occupied).

    Coordinates use SI meters in world space and integer (gx, gy) indices
    in grid space where gx in [0, width) and gy in [0, height).
    """

    def __init__(
        self,
        width: int,
        height: int,
        resolution: float = 1.0,
        origin_x: float = 0.0,
        origin_y: float = 0.0,
    ) -> None:
        if width <= 0 or height <= 0:
            raise ValueError("Grid width and height must be positive.")
        if resolution <= 0.0:
            raise ValueError("Grid resolution must be positive.")

        self.width = width
        self.height = height
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.grid = np.zeros((height, width), dtype=np.uint8)

    def in_bounds(self, gx: int, gy: int) -> bool:
        """Return True if (gx, gy) lies inside the grid."""
        return 0 <= gx < self.width and 0 <= gy < self.height

    def is_free(self, gx: int, gy: int) -> bool:
        """Return True if (gx, gy) is inside bounds and unoccupied."""
        return self.in_bounds(gx, gy) and self.grid[gy, gx] == 0

    def set_obstacle(self, gx: int, gy: int) -> None:
        """Mark cell (gx, gy) as occupied if in bounds."""
        if self.in_bounds(gx, gy):
            self.grid[gy, gx] = 1

    def set_obstacles(self, cells: Iterable[Tuple[int, int]]) -> None:
        """Mark multiple (gx, gy) cells as occupied."""
        for gx, gy in cells:
            self.set_obstacle(gx, gy)

    def add_rectangular_obstacle(
        self, x_min: int, y_min: int, x_max: int, y_max: int
    ) -> None:
        """Fill an inclusive rectangular block [x_min..x_max, y_min..y_max] as occupied."""
        for gx in range(x_min, x_max + 1):
            for gy in range(y_min, y_max + 1):
                self.set_obstacle(gx, gy)

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        """Convert world coordinates (m) to integer grid indices (gx, gy)."""
        gx = int(np.floor((x - self.origin_x) / self.resolution))
        gy = int(np.floor((y - self.origin_y) / self.resolution))
        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        """Convert grid indices (gx, gy) to cell-center world coordinates (m)."""
        x = self.origin_x + (gx + 0.5) * self.resolution
        y = self.origin_y + (gy + 0.5) * self.resolution
        return float(x), float(y)

    def neighbors(
        self, gx: int, gy: int, allow_diagonal: bool = True
    ) -> List[Tuple[int, int, float]]:
        """Return free neighbor cells as (nx, ny, step_cost)."""
        motions = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
        ]
        if allow_diagonal:
            diag = float(np.sqrt(2.0))
            motions.extend(
                [
                    (1, 1, diag),
                    (1, -1, diag),
                    (-1, 1, diag),
                    (-1, -1, diag),
                ]
            )

        result: List[Tuple[int, int, float]] = []
        for dx, dy, cost in motions:
            nx, ny = gx + dx, gy + dy
            if self.is_free(nx, ny):
                # Prevent corner-cutting through diagonal obstacles
                if dx != 0 and dy != 0:
                    if not (self.is_free(gx + dx, gy) and self.is_free(gx, gy + dy)):
                        continue
                result.append((nx, ny, cost * self.resolution))
        return result
