"""Coordinate conversions between ROS 2 and the tool contract.

ROS (the `map` frame): metres, x and y on the floor, yaw in radians counter-clockwise from +x.
The contract (AI2-THOR style, what the brain and the copied modules speak): metres, floor
positions as `x`/`z` with `y` up, yaw in degrees clockwise from +z (90 = +x).

The mapping is `sim.x = ros.x`, `sim.z = ros.y`, `sim.yaw = (90 - degrees(theta)) mod 360`. It
is not a mirror: a contract yaw of 0 faces +z = +ros.y, 90 faces +x = +ros.x, and the yaw grows
clockwise seen from above in both pictures, so the copied modules (describe's bearings, the
perception geometry, the map overlays with their forward vector (sin yaw, cos yaw)) work
untouched. The rendered map has +ros.x to the right and +ros.y downward, as the simulator's.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

from gpt_pet_mcp import config


def wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def yaw_to_sim(theta_rad: float) -> float:
    """ROS yaw (radians, counter-clockwise from +x) -> contract yaw (degrees, clockwise from +z)."""
    return (90.0 - math.degrees(theta_rad)) % 360.0


def yaw_to_ros(yaw_deg: float) -> float:
    """Contract yaw -> ROS yaw in radians, wrapped to (-pi, pi]."""
    return math.radians(wrap_deg(90.0 - yaw_deg))


def to_sim_xz(x_ros: float, y_ros: float) -> Tuple[float, float]:
    return float(x_ros), float(y_ros)


def to_ros_xy(x_sim: float, z_sim: float) -> Tuple[float, float]:
    return float(x_sim), float(z_sim)


def yaw_of_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(theta_rad: float) -> Tuple[float, float, float, float]:
    """(x, y, z, w) of a rotation about +z."""
    return 0.0, 0.0, math.sin(theta_rad / 2.0), math.cos(theta_rad / 2.0)


@dataclass(frozen=True)
class Pose2D:
    """The robot's pose in contract terms: floor position (x, z) and yaw in degrees."""

    x: float
    z: float
    yaw_deg: float

    @classmethod
    def from_ros(cls, x: float, y: float, theta_rad: float) -> "Pose2D":
        sx, sz = to_sim_xz(x, y)
        return cls(sx, sz, yaw_to_sim(theta_rad))

    @property
    def position(self) -> Dict[str, float]:
        return {"x": self.x, "y": 0.0, "z": self.z}

    @property
    def xz(self) -> Tuple[float, float]:
        return self.x, self.z

    @property
    def theta_ros(self) -> float:
        return yaw_to_ros(self.yaw_deg)

    def forward(self) -> Tuple[float, float]:
        """Unit forward vector in contract coordinates (sin yaw, cos yaw)."""
        rad = math.radians(self.yaw_deg)
        return math.sin(rad), math.cos(rad)

    def camera_position(
        self, height_m: float = config.CAMERA_HEIGHT_M, forward_m: float = config.CAMERA_FORWARD_M
    ) -> Dict[str, float]:
        fx, fz = self.forward()
        return {"x": self.x + forward_m * fx, "y": height_m, "z": self.z + forward_m * fz}

    def payload(self) -> Dict[str, float]:
        """The `agent` block of the contract: x/z to 2 dp, yaw to 1 dp."""
        return {"x": round(self.x, 2) + 0.0, "z": round(self.z, 2) + 0.0, "yaw": round(self.yaw_deg, 1) + 0.0}


def bearing_to(pose: Pose2D, target_xz: Tuple[float, float]) -> float:
    """Where a target lies relative to the robot's heading: degrees, positive to the right."""
    dx = target_xz[0] - pose.x
    dz = target_xz[1] - pose.z
    return wrap_deg(math.degrees(math.atan2(dx, dz)) - pose.yaw_deg)


def route_carrot(path: Sequence[Tuple[float, float]], at_xz: Tuple[float, float], lookahead_m: float) -> Optional[Tuple[float, float]]:
    """The point `lookahead_m` along the polyline `path` from the point on it nearest `at_xz`
    (the path's end when less is left). Measuring from the nearest point, not from a corner
    count, keeps it ahead of a robot that cut a corner. None for an empty path."""
    if not path:
        return None
    if len(path) == 1:
        return path[0]
    best_d, best_i, best_t = math.inf, 0, 0.0
    for i in range(len(path) - 1):
        (ax, az), (bx, bz) = path[i], path[i + 1]
        dx, dz = bx - ax, bz - az
        seg2 = dx * dx + dz * dz
        t = 0.0 if seg2 <= 1e-12 else max(0.0, min(1.0, ((at_xz[0] - ax) * dx + (at_xz[1] - az) * dz) / seg2))
        d = math.hypot(ax + t * dx - at_xz[0], az + t * dz - at_xz[1])
        if d < best_d:
            best_d, best_i, best_t = d, i, t
    left = lookahead_m
    (ax, az), (bx, bz) = path[best_i], path[best_i + 1]
    px, pz = ax + best_t * (bx - ax), az + best_t * (bz - az)
    for i in range(best_i, len(path) - 1):
        bx, bz = path[i + 1]
        seg = math.hypot(bx - px, bz - pz)
        if seg >= left:
            return (px + (bx - px) * left / seg, pz + (bz - pz) * left / seg)
        left -= seg
        px, pz = bx, bz
    return path[-1]


def route_offset_deg(pose: Pose2D, path: Sequence[Tuple[float, float]], lookahead_m: float = 0.5, min_ahead_m: float = 0.3) -> Optional[float]:
    """Where the route ahead lies relative to the robot's heading (degrees, positive to the
    right): the bearing to `route_carrot`. None when that point is within `min_ahead_m` of the
    robot (at the goal, turning to face it): no route direction to judge."""
    carrot = route_carrot(path, pose.xz, lookahead_m)
    if carrot is None or math.hypot(carrot[0] - pose.x, carrot[1] - pose.z) < min_ahead_m:
        return None
    return bearing_to(pose, carrot)


def lane_faces_route(offset_deg: Optional[float], align_deg: float) -> bool:
    """Whether the camera's lane looks along the route: no route direction to judge, the check
    switched to ignore headings (`align_deg` <= 0), or the route within `align_deg` of ahead."""
    return offset_deg is None or align_deg <= 0.0 or abs(offset_deg) <= align_deg


def heading_toward(from_xz: Tuple[float, float], to_xz: Tuple[float, float]) -> float:
    """The contract yaw that faces from one floor point toward another."""
    return math.degrees(math.atan2(to_xz[0] - from_xz[0], to_xz[1] - from_xz[1])) % 360.0


def dist_xz(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])
