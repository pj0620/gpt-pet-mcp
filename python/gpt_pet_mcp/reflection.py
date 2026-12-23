"""Reflections: detections that sit behind an obstacle with nothing at their own spot.

A mirror fools both depth sensors. The Kinect measures the reflected path, so a vase reflected in a
mirror 1 m away comes out 2 m away, behind the wall. The lidar also sees through the glass. What
gives the reflection away is the global costmap. The sight line from the robot crosses an obstacle
first, the mirror's frame or the furniture it stands on. Then, where the object should be, the lidar
has never seen anything, so the cells there are unknown or free. A real object either stands in
the lidar's plane, so its own cells are obstacles (a plant pot, a washing machine), or it is in
plain view.

Measured on the 2026-12-22 robot run at the hallway mirror: six phantom destinations (Cabinet,
Vase, HousePlant, Fridge, all 2.0-2.4 m away behind a mirror 0.7-1.0 m away) have an obstacle 0.6-0.85
m along their sight line and no obstacle within 0.25 m of their position. The real plants in the
same hallway also have obstacles along their sight lines (the shelf beside them), but their own
cells are obstacles.

Pure numpy, no ROS: the offline tests replay the costmap recorded on that run.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from gpt_pet_mcp import config


def _cost(grid: np.ndarray, origin: Tuple[float, float], res: float, x: float, z: float) -> int:
    col = int(math.floor((x - origin[0]) / res))
    row = int(math.floor((z - origin[1]) / res))
    if 0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]:
        return int(grid[row, col])
    return -1


def support_cost(grid: np.ndarray, origin: Tuple[float, float], res: float, x: float, z: float, radius_m: float) -> int:
    """The highest cost within `radius_m` of (x, z); -1 when every cell there is unknown or off the grid."""
    col = (x - origin[0]) / res
    row = (z - origin[1]) / res
    r = radius_m / res
    r0, r1 = max(0, int(math.floor(row - r))), min(grid.shape[0], int(math.ceil(row + r)) + 1)
    c0, c1 = max(0, int(math.floor(col - r))), min(grid.shape[1], int(math.ceil(col + r)) + 1)
    if r1 <= r0 or c1 <= c0:
        return -1
    rows, cols = np.mgrid[r0:r1, c0:c1]
    near = (rows + 0.5 - row) ** 2 + (cols + 0.5 - col) ** 2 <= r * r
    patch = grid[r0:r1, c0:c1][near]
    return int(patch.max()) if patch.size else -1


def occluder_m(
    grid: np.ndarray,
    origin: Tuple[float, float],
    res: float,
    from_xz: Tuple[float, float],
    to_xz: Tuple[float, float],
    min_cost: int = config.REFLECTION_MIN_COST,
    start_m: float = config.REFLECTION_START_M,
    behind_m: float = config.REFLECTION_BEHIND_M,
    support_radius_m: float = config.REFLECTION_SUPPORT_R_M,
) -> Optional[float]:
    """How far along the sight line from `from_xz` to `to_xz` the obstacle is that hides the
    object, when the object looks like a reflection. Otherwise None. It looks like one when a cell
    of cost `min_cost` or more lies on the line between `start_m` from the robot (its own footprint
    is cleared) and `behind_m` short of the object, and no cell within `support_radius_m` of the
    object reaches `min_cost`."""
    (x0, z0), (x1, z1) = from_xz, to_xz
    dist = math.hypot(x1 - x0, z1 - z0)
    if dist < start_m + behind_m:
        return None
    if support_cost(grid, origin, res, x1, z1, support_radius_m) >= min_cost:
        return None  # the lidar sees something where the object is: it is real
    ux, uz = (x1 - x0) / dist, (z1 - z0) / dist
    step = res / 2.0
    s = start_m
    while s <= dist - behind_m:
        cost = _cost(grid, origin, res, x0 + s * ux, z0 + s * uz)
        if cost >= min_cost:
            return s
        s += step
    return None
