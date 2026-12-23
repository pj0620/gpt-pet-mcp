"""Offline: the Nav2 lane check waits while the robot faces away from its route.

The poses and the route come from robot run 3 (2026-12-23, trace run-20261223T051852Z). In tick
10 a drive to the hallway doorway started at (-0.18, -5.54) facing 128.7 degrees, toward the
laundry corner, and the lane check stopped it at "0.00 m" within 0.6 s, before Nav2 had turned
the robot. After a back-up and a turn the same drive went 4.48 m up the hallway; ROUTE is where
the robot drove then (the trace's 1 Hz samples).
"""

from __future__ import annotations

import pytest

from gpt_pet_mcp import config
from gpt_pet_mcp.frames import Pose2D, lane_faces_route, route_carrot, route_offset_deg

ROUTE = [
    (-0.25, -5.48),
    (-0.04, -5.12),
    (0.04, -4.74),
    (0.11, -4.14),
    (0.22, -3.10),
    (0.21, -2.55),
    (0.08, -2.00),
    (-0.02, -1.60),
]


def offset(x: float, z: float, yaw: float, path=ROUTE) -> float | None:
    return route_offset_deg(Pose2D(x, z, yaw), path, config.NAV_LANE_LOOKAHEAD_M, config.NAV_LANE_ROUTE_MIN_M)


def test_the_stopped_drive_faced_away_from_its_route():
    off = offset(-0.18, -5.54, 128.7, [(-0.18, -5.54), *ROUTE[1:]])
    assert off is not None and abs(off) > 90
    assert not lane_faces_route(off, config.NAV_LANE_ALIGN_DEG)


@pytest.mark.parametrize(
    "x, z, yaw",
    [
        (-0.25, -5.38, 57.2),  # the retry, just after its start (Gemini had turned the robot first)
        (-0.04, -5.12, 11.3),
        (0.11, -4.14, 8.2),
        (0.21, -2.55, 356.4),
        (0.08, -2.00, 343.8),
    ],
)
def test_the_check_runs_along_the_driven_route(x, z, yaw):
    off = offset(x, z, yaw)
    assert lane_faces_route(off, config.NAV_LANE_ALIGN_DEG), off


def test_at_the_goal_there_is_nothing_to_judge():
    assert offset(-0.02, -1.62, 120.0) is None  # turning to face the goal: the check runs as before
    assert lane_faces_route(None, config.NAV_LANE_ALIGN_DEG)


def test_zero_switches_the_heading_rule_off():
    assert lane_faces_route(170.0, 0.0)


def test_the_carrot_stays_ahead_of_a_cut_corner():
    # an L-shaped route: 2 m along +z, then 2 m along +x; the robot cut the corner by 0.4 m and
    # faces +x. The corner itself is behind-left of it, the carrot ahead.
    path = [(0.0, 0.0), (0.0, 2.0), (2.0, 2.0)]
    pose = Pose2D(0.4, 1.7, 90.0)
    carrot = route_carrot(path, pose.xz, 0.5)
    assert carrot is not None and carrot[0] > 0.4 and carrot[1] == pytest.approx(2.0)
    assert lane_faces_route(route_offset_deg(pose, path, 0.5, 0.3), 45.0)


def test_the_carrot_walks_round_corners_and_stops_at_the_end():
    path = [(0.0, 0.0), (0.0, 0.3), (1.0, 0.3)]
    assert route_carrot(path, (0.0, 0.0), 0.5) == pytest.approx((0.2, 0.3))
    assert route_carrot(path, (0.0, 0.0), 5.0) == (1.0, 0.3)
    assert route_carrot([(1.0, 1.0)], (0.0, 0.0), 0.5) == (1.0, 1.0)
    assert route_carrot([], (0.0, 0.0), 0.5) is None
