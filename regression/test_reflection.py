"""Reflections in a mirror, replayed on the global costmap recorded at the end of the 2026-12-22
robot run (the hallway mirror). Each case is a destination the robot actually saw on that run:
where it stood and the bearing and distance of the detection (bearings from the box centres in the
run's frames, traces/run-20261223T044244Z in gpt-pet-v2)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from gpt_pet_mcp.reflection import occluder_m, support_cost

DATA = Path(__file__).parent / "data" / "costmap-2026-12-22-hallway-mirror.npz"


@pytest.fixture(scope="module")
def costmap():
    d = np.load(DATA)
    return d["data"], (float(d["ox"]), float(d["oy"])), float(d["res"])


def _target(x, z, bearing_deg, dist_m):
    b = math.radians(bearing_deg)
    return x + dist_m * math.sin(b), z + dist_m * math.cos(b)


# (robot x, z, bearing, distance) of the reflections: the mirror stands ~0.9 m away at 200-212 degrees
PHANTOMS = {
    "cabinet, frame 20": (-0.14, -5.70, 200.6, 2.0),
    "vase, frame 16": (-0.14, -5.70, 212.5, 2.1),
    "houseplant, frame 14": (-0.06, -5.53, 204.1, 2.4),
    "vase, frame 13": (-0.12, -5.53, 203.5, 2.3),
    "cabinet, frame 13": (-0.12, -5.53, 203.5, 2.2),
}

# real objects whose sight lines also cross obstacles (the shelf beside them in the hallway)
REAL = {
    "snake plant beside the shelf, frame 4": (0.27, -0.92, 197.5, 3.0),
    "snake plant beside the shelf, frame 7": (0.11, -2.10, 195.4, 1.8),
    "sink up close, frame 25": (-0.14, -5.71, 256.4, 0.8),
}


@pytest.mark.parametrize("name", sorted(PHANTOMS))
def test_a_reflection_behind_the_mirror_is_hidden(costmap, name):
    x, z, bearing, dist = PHANTOMS[name]
    hidden = occluder_m(*costmap, (x, z), _target(x, z, bearing, dist))
    assert hidden is not None, name
    assert 0.5 <= hidden <= 1.0  # the mirror and what stands under it


@pytest.mark.parametrize("name", sorted(REAL))
def test_a_real_object_is_kept(costmap, name):
    x, z, bearing, dist = REAL[name]
    assert occluder_m(*costmap, (x, z), _target(x, z, bearing, dist)) is None, name


def test_an_object_in_the_lidar_plane_supports_itself(costmap):
    x, z, bearing, dist = REAL["snake plant beside the shelf, frame 4"]
    assert support_cost(*costmap, *_target(x, z, bearing, dist), 0.25) >= 99


def test_off_the_grid_is_unknown(costmap):
    assert support_cost(*costmap, 100.0, 100.0, 0.25) == -1


def test_a_clear_line_hides_nothing():
    grid = np.zeros((40, 40), dtype=np.int8)
    assert occluder_m(grid, (0.0, 0.0), 0.05, (0.2, 0.2), (1.8, 1.8)) is None


def test_an_obstacle_with_nothing_beyond_it_hides_what_is_beyond():
    grid = np.zeros((40, 40), dtype=np.int8)
    grid[:, 20] = 100  # a wall across x = 1.0 m
    assert occluder_m(grid, (0.0, 0.0), 0.05, (0.2, 1.0), (1.9, 1.0)) == pytest.approx(0.8, abs=0.03)


def test_an_object_just_behind_its_obstacle_is_kept():
    grid = np.zeros((40, 40), dtype=np.int8)
    grid[:, 20] = 100  # a counter front at x = 1.0 m, the vase 0.3 m behind it
    assert occluder_m(grid, (0.0, 0.0), 0.05, (0.2, 1.0), (1.3, 1.0)) is None
