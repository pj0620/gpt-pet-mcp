"""Views, destinations, the map and the camera tilt on the real robot (the Kinect on, SLAM running).

    GPTPET_MCP_ROBOT_OK=1 pytest regression/test_robot_view_live.py -m robot
"""

from __future__ import annotations

import io
import math
from typing import Tuple

import pytest
from PIL import Image

from gpt_pet_mcp import config
from regression.support import call, image_blocks, text_blocks, tool_json

pytestmark = [pytest.mark.robot, pytest.mark.timeout(300)]


async def test_view_has_the_frame_and_the_payload(robot_url):
    result = await call(robot_url, "get_current_view")
    images = image_blocks(result)
    assert len(images) == 1 and images[0][0] == "image/jpeg"
    img = Image.open(io.BytesIO(images[0][1]))
    assert img.width == config.FRAME_WIDTH_PX and img.height == round(config.FRAME_WIDTH_PX * 480 / 640)
    assert len(text_blocks(result)) == 1
    payload = tool_json(result)
    assert set(payload) == {"agent", "camera", "attention", "destinations", "note"}
    assert set(payload["agent"]) == {"x", "z", "yaw"}
    assert payload["camera"]["tilt_deg"] == 0.0 and 0.25 <= payload["camera"]["height_m"] <= 0.35
    assert payload["attention"]["state"] == "off"
    markers = [d["marker"] for d in payload["destinations"]]
    assert markers == list(range(1, len(markers) + 1))
    for dest in payload["destinations"]:
        assert dest["id"].startswith(("obj:", "psg:"))
        assert dest["kind"] in ("object", "passage")
        assert dest["description"].lower().startswith(dest["label"].lower()) or dest["kind"] == "passage"


async def test_list_destinations_remembers_the_view(robot_url):
    view = tool_json(await call(robot_url, "get_current_view"))
    known = tool_json(await call(robot_url, "list_destinations"))["destinations"]
    ids = {d["id"] for d in known}
    assert {d["id"] for d in view["destinations"]} <= ids
    for dest in known:
        assert len(dest["target"]) == 2


def _vertical_shift_px(before: bytes, after: bytes, max_shift: int = 330, min_overlap: int = 60) -> float:
    """How far the scene moved down between two frames: the row offset with the best normalised
    correlation, searched explicitly (a 27 degree tilt moves the scene ~209 px, more than half the
    frame, where an FFT correlation wraps around). Tilting up by a moves the scene down by
    about fy * tan(a)."""
    import numpy as np

    a = np.asarray(Image.open(io.BytesIO(before)).convert("L"), dtype=np.float64)[::2, ::2]
    b = np.asarray(Image.open(io.BytesIO(after)).convert("L"), dtype=np.float64)[::2, ::2]
    h = a.shape[0]
    best_dy, best_score = 0, -2.0
    for dy in range(-max_shift // 2, max_shift // 2 + 1):  # rows of the half-size image
        if h - abs(dy) < min_overlap // 2:
            continue
        pa = a[: h - dy] if dy >= 0 else a[-dy:]
        pb = b[dy:] if dy >= 0 else b[: h + dy]
        pa, pb = pa - pa.mean(), pb - pb.mean()
        score = float((pa * pb).sum() / (np.sqrt((pa * pa).sum() * (pb * pb).sum()) + 1e-9))
        if score > best_score:
            best_dy, best_score = dy, score
    return float(best_dy * 2)


async def _view_frame(robot_url) -> Tuple[dict, bytes]:
    """The view's payload and the raw colour frame (view://rgb, no annotation boxes)."""
    from fastmcp import Client

    view = tool_json(await call(robot_url, "get_current_view"))
    async with Client(robot_url) as client:
        contents = await client.read_resource("view://rgb")
    import base64

    return view, base64.b64decode(contents[0].blob)


async def test_look_up_and_straight(robot_url):
    """The texts and the reported angle, and that the camera physically moved: a view after
    looking up shows the scene shifted down by the tilt (11-26 this passed on texts alone while the
    Kinect's motor never moved)."""
    await call(robot_url, "do_look", {"direction": "straight"})  # whatever a previous run left behind
    level_view, level_jpeg = await _view_frame(robot_url)
    assert level_view["camera"]["tilt_deg"] == 0.0
    up = tool_json(await call(robot_url, "do_look", {"direction": "up"}))
    up = up["result"] if isinstance(up, dict) else up
    assert up.startswith("Camera tilted up 27 degrees"), up
    up_view, up_jpeg = await _view_frame(robot_url)
    assert up_view["camera"]["tilt_deg"] == 27.0
    shift = _vertical_shift_px(level_jpeg, up_jpeg)
    expected = 410.0 * math.tan(math.radians(27.0))  # fy of the 500 px frame
    print(f"look up: scene moved {shift:.0f} px down (expected about {expected:.0f})")
    assert 0.5 * expected <= shift <= 1.5 * expected, f"the camera did not tilt: scene moved {shift:.0f} px"
    straight = tool_json(await call(robot_url, "do_look", {"direction": "straight"}))
    straight = straight["result"] if isinstance(straight, dict) else straight
    assert straight.startswith("Camera level"), straight
    back_view, back_jpeg = await _view_frame(robot_url)
    assert back_view["camera"]["tilt_deg"] == 0.0
    back = _vertical_shift_px(level_jpeg, back_jpeg)
    print(f"look straight: {back:.0f} px from the first level view")
    assert abs(back) <= 0.15 * expected, f"the camera did not come back level: {back:.0f} px"


async def test_map_shows_the_robot(robot_url):
    images = image_blocks(await call(robot_url, "get_map"))
    img = Image.open(io.BytesIO(images[0][1])).convert("RGB")
    assert img.width > 100 and img.height > 100, "a real map, not the placeholder"
    reds = sum(count for count, colour in (img.getcolors(maxcolors=1 << 20) or []) if colour == config.AGENT_COLOR)
    assert reds > 0, "the robot triangle must be drawn"


async def test_rgb_resource_is_a_png(robot_url):
    from fastmcp import Client

    async with Client(robot_url) as client:
        contents = await client.read_resource("view://rgb")
    assert contents and contents[0].mimeType == "image/png"
