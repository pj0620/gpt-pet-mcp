#!/usr/bin/env python3
"""Operator session for the tilt guard: one physical action, checked and recorded automatically.

Waits for the robot-side guard (/tilt_guard/status) to say the robot is stopped, which happens
when the operator lifts the front of the robot; while it is up, calls the MCP tools and checks
they refuse with the tilt reason (do_move, do_rotate, and a set_nav_goal when a destination
exists); then waits for the release once the robot is set down and checks a move works again.
The IMU (/imu/data_raw) and the guard's status are recorded throughout, for
gpt-pet-v2/python/tests/data/imu/. Nobody has to type while holding the robot.

Runs on pj-ubuntu, where ROS 2 and the MCP server's venv are:
    cd ~/gpt-pet-mcp && source /opt/ros/humble/setup.bash && source env/pj-ubuntu.env \\
      && uv run python scripts/tilt_session.py --record /tmp/imu/lift.csv
Prints a JSON summary; exit code 0 when every check passed.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
import threading
import time
from typing import Any, Dict, List, Optional

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy  # noqa: E402
from fastmcp.exceptions import ToolError  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from regression.support import call, tool_json  # noqa: E402

BLOCKER = "something under the wheels"
TERMINAL = {"succeeded", "failed", "canceled"}


class Recorder:
    """Spins an rclpy node on a thread: the latest guard status, and every IMU sample to a CSV."""

    def __init__(self, record: Optional[str], imu_topic: str) -> None:
        rclpy.init()
        self.node = rclpy.create_node("tilt_session")
        self.status: Optional[Dict[str, Any]] = None
        self.statuses: List[Dict[str, Any]] = []
        self.samples = 0
        self._t0: Optional[float] = None
        self._csv = open(record, "w", encoding="utf-8") if record else None
        self._status_log = open(record.rsplit(".", 1)[0] + ".status.jsonl", "w", encoding="utf-8") if record else None
        if self._csv:
            self._csv.write("t,ax,ay,az\n")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
        self.node.create_subscription(String, "/tilt_guard/status", self._on_status, latched)
        self.node.create_subscription(Imu, imu_topic, self._on_imu, qos_profile_sensor_data)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _now(self) -> float:
        now = time.monotonic()
        if self._t0 is None:
            self._t0 = now
        return now - self._t0

    def _on_status(self, msg: String) -> None:
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        status["t"] = round(self._now(), 3)
        self.status = status
        self.statuses.append(status)
        if self._status_log:
            self._status_log.write(json.dumps(status, separators=(",", ":")) + "\n")

    def _on_imu(self, msg: Imu) -> None:
        a = msg.linear_acceleration
        t = self._now()
        self.samples += 1
        if self._csv:
            self._csv.write(f"{t:.4f},{a.x:.5f},{a.y:.5f},{a.z:.5f}\n")

    def _spin(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        for handle in (self._csv, self._status_log):
            if handle:
                handle.close()
        self.node.destroy_node()
        rclpy.shutdown()


async def wait_for(recorder: Recorder, stopped: bool, timeout_s: float) -> Optional[Dict[str, Any]]:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        status = recorder.status
        if status is not None and bool(status.get("stopped")) == stopped:
            return status
        await asyncio.sleep(0.1)
    return None


async def session(url: str, recorder: Recorder, wait_s: float) -> Dict[str, Any]:
    checks: Dict[str, Any] = {}

    def check(name: str, ok: bool, detail: Any) -> None:
        checks[name] = {"ok": bool(ok), "detail": detail}
        print(f"{'PASS' if ok else 'FAIL'} {name}: {detail}", flush=True)

    first = await wait_for(recorder, False, 15.0)
    if first is None:
        check("guard_present", False, "no /tilt_guard/status seen in 15 s (is the robot's client launch up?)")
        return {"checks": checks}
    check("guard_present", True, {k: first.get(k) for k in ("tilt_deg", "pitch_deg", "roll_deg", "stop_deg")})
    print(f"\n>>> waiting up to {wait_s:.0f} s for the robot to be lifted (the guard to stop it)", flush=True)
    stopped = await wait_for(recorder, True, wait_s)
    if stopped is None:
        check("stopped", False, "the guard never reported stopped")
        return {"checks": checks}
    t_stopped = time.monotonic()
    check("stopped", True, {k: stopped.get(k) for k in ("reason", "tilt_deg", "pitch_deg", "roll_deg", "escape", "onset")})

    text = tool_json(await call(url, "do_move", {"action": "MoveAhead", "moveMagnitude": 0.1}))
    check("do_move_refused", BLOCKER in text and text.endswith("did not move"), text)
    turn = tool_json(await call(url, "do_rotate", {"action": "RotateLeft", "degrees": 20}))
    check("do_rotate_refused", turn.startswith("Rotate blocked") and BLOCKER in turn, turn)
    listed = tool_json(await call(url, "list_destinations"))
    targets = [d for d in (listed.get("destinations") or []) if d.get("id")]
    if targets:
        try:
            result = tool_json(await call(url, "set_nav_goal", {"destination_id": targets[0]["id"]}))
        except ToolError as exc:
            # the server refused the goal before any drive (no path: a destination from an older map)
            check("nav_goal_failed_for_tilt", True, f"skipped: {targets[0]['id']} refused ({exc})"[:200])
        else:
            status = tool_json(await call(url, "get_nav_status"))
            deadline = time.monotonic() + 30.0
            while status.get("state") not in TERMINAL and time.monotonic() < deadline:
                await asyncio.sleep(0.5)
                status = tool_json(await call(url, "get_nav_status"))
            check("nav_goal_failed_for_tilt", status.get("state") == "failed" and BLOCKER in (status.get("reason") or ""), {"goal": result.get("goal_id"), "state": status.get("state"), "reason": status.get("reason")})
    else:
        check("nav_goal_failed_for_tilt", True, "skipped: no destinations known yet")
    peak = max((s.get("tilt_deg") or 0.0) for s in recorder.statuses if s.get("stopped"))

    print("\n>>> checks done; waiting for the robot to be set down (the guard to release)", flush=True)
    released = await wait_for(recorder, False, wait_s)
    if released is None:
        check("released", False, "the guard never released")
        return {"checks": checks, "peak_tilt_deg": peak}
    held_s = time.monotonic() - t_stopped
    check("released", True, {"held_s": round(held_s, 1), "peak_tilt_deg": peak, "tilt_now_deg": released.get("tilt_deg")})
    await asyncio.sleep(1.0)
    ahead = tool_json(await call(url, "do_move", {"action": "MoveAhead", "moveMagnitude": 0.1}))
    check("moves_again", ahead.startswith("Successfully moved"), ahead)
    back = tool_json(await call(url, "do_move", {"action": "MoveBack", "moveMagnitude": 0.1}))
    check("moves_back", back.startswith("Successfully moved"), back)
    return {"checks": checks, "peak_tilt_deg": peak, "held_s": round(held_s, 1)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--url", default=os.environ.get("GPTPET_MCP_ROBOT_URL", "http://127.0.0.1:8000/mcp"))
    parser.add_argument("--record", metavar="FILE", help="IMU CSV (t,ax,ay,az); the guard's statuses go to FILE's .status.jsonl")
    parser.add_argument("--wait-s", type=float, default=600.0, help="how long to wait for the lift, and for the release")
    parser.add_argument("--imu-topic", default="/imu/data_raw")
    args = parser.parse_args()
    recorder = Recorder(args.record, args.imu_topic)
    try:
        summary = asyncio.run(session(args.url, recorder, args.wait_s))
    finally:
        recorder.close()
    summary["imu_samples"] = recorder.samples
    summary["record"] = args.record
    print(json.dumps(summary, indent=1))
    return 0 if all(c["ok"] for c in summary["checks"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
