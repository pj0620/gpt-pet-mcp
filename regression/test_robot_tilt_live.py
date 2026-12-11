"""The tilt guard through the MCP tools, on the real robot.

The robot-side guard (gpt-pet-v2 bot_ws `startup/scripts/tilt_guard.py`) zeros every drive
command while the body is tilted; this server notices and says why. Two parts:

- level: the guard relays commands, so a short move still works (and the robot comes back).
- lifted (needs an operator, `GPTPET_MCP_TILT_OPERATOR=1`): when cued, lift the front of the robot
  about 5 cm and hold it; a move is refused with "something under the wheels", a goal fails with
  the same reason; set it down and the next move works again. The robot's wheels never turn while
  it is lifted: the guard zeros the commands before they reach the controller.

Run on a machine that reaches the robot server, with the robot on clear floor:
    GPTPET_MCP_ROBOT_OK=1 pytest regression/test_robot_tilt_live.py -m robot
    GPTPET_MCP_ROBOT_OK=1 GPTPET_MCP_TILT_OPERATOR=1 pytest regression/test_robot_tilt_live.py -m robot -s
"""

from __future__ import annotations

import asyncio
import os
import re
import time

import pytest
from fastmcp.exceptions import ToolError

from regression.support import call, tool_json

pytestmark = [pytest.mark.robot, pytest.mark.timeout(600)]

OPERATOR_ENV = "GPTPET_MCP_TILT_OPERATOR"
BLOCKER = "something under the wheels"
TERMINAL = {"succeeded", "failed", "canceled"}


@pytest.fixture(autouse=True)
async def _stopped_after(robot_url):
    yield
    await call(robot_url, "cancel_nav")


async def _move(url: str, action: str, metres: float) -> str:
    return tool_json(await call(url, "do_move", {"action": action, "moveMagnitude": metres}))


def _cue(text: str) -> None:
    print(f"\n>>> OPERATOR: {text}", flush=True)


def _moved_m(text: str, asked: float) -> float:
    """Metres a do_move text reports: the full distance, or the part before something stopped it."""
    if text.startswith("Successfully moved"):
        return asked
    match = re.match(r"Moved (\d+\.\d+) of", text)
    return float(match.group(1)) if match else 0.0


async def test_a_level_robot_moves_through_the_guard(robot_url):
    # the guard relays a level robot's commands: the wheels turn. Furniture inside the Kinect lane
    # check's 0.6 m may end the move early; it still has to have moved, and never for the guard.
    text = await _move(robot_url, "MoveAhead", 0.2)
    assert BLOCKER not in text, f"the guard held a level robot: {text}"
    moved = _moved_m(text, 0.2)
    assert moved >= 0.05, f"the robot did not move through the guard: {text}"
    back = await _move(robot_url, "MoveBack", round(moved, 2))
    assert BLOCKER not in back, back
    assert _moved_m(back, moved) >= 0.05, back


async def test_a_lifted_robot_refuses_to_move_and_recovers_once_set_down(robot_url):
    if os.environ.get(OPERATOR_ENV) != "1":
        pytest.skip(f"needs an operator to lift the robot: set {OPERATOR_ENV}=1 and run with -s for the cues")
    _cue("lift the FRONT of the robot about 5 cm and hold it there (hands clear of the wheels) - 10 s")
    await asyncio.sleep(10.0)

    text = await _move(robot_url, "MoveAhead", 0.1)
    assert BLOCKER in text and text.endswith("did not move"), f"a lifted robot should not move: {text}"
    turn = tool_json(await call(robot_url, "do_rotate", {"action": "RotateLeft", "degrees": 20}))
    assert turn.startswith("Rotate blocked") and BLOCKER in turn, turn

    listed = tool_json(await call(robot_url, "list_destinations"))
    targets = [d for d in (listed.get("destinations") or []) if d.get("id")]
    if targets:
        try:
            result = tool_json(await call(robot_url, "set_nav_goal", {"destination_id": targets[0]["id"]}))
        except ToolError as exc:
            # refused before any drive (no path: a destination remembered from an older map)
            print(f"\nset_nav_goal skipped: {exc}", flush=True)
        else:
            assert "goal_id" in result, result
            deadline = time.monotonic() + 30.0
            status = tool_json(await call(robot_url, "get_nav_status"))
            while status.get("state") not in TERMINAL and time.monotonic() < deadline:
                await asyncio.sleep(0.5)
                status = tool_json(await call(robot_url, "get_nav_status"))
            assert status.get("state") == "failed", status
            assert BLOCKER in (status.get("reason") or ""), status

    _cue("set the robot DOWN on the floor, level, and step back - 10 s")
    await asyncio.sleep(10.0)
    text = await _move(robot_url, "MoveAhead", 0.1)
    assert text.startswith("Successfully moved"), f"the guard did not release once level: {text}"
    back = await _move(robot_url, "MoveBack", 0.1)
    assert back.startswith("Successfully moved"), back
