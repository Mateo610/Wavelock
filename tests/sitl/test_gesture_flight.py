"""Fly SITL with gestures only: a scripted hand session goes gesture engine -> arbiter -> ArduPilot.

    sim/run_sitl.sh &
    WAVELOCK_SITL=tcp:127.0.0.1:5760 pytest -m sitl -s tests/sitl/test_gesture_flight.py
"""

import math
import os

import pytest

from ground.gesture.replay import demo_frames, run
from ground.link import MavLink
from ground.station import Station

URL = os.environ.get("WAVELOCK_SITL")
pytestmark = [pytest.mark.sitl, pytest.mark.skipif(not URL, reason="set WAVELOCK_SITL to run SITL scenarios")]


def test_gesture_session_flies_and_lands(tmp_path):
    link = MavLink(URL)
    link.connect(timeout=60)
    assert link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    assert link.ensure_origin(60)
    assert link.wait_for(lambda s: s.prearm_ok, 120), f"never ready to arm: {link.statustext[-3:]}"
    station = Station(link, log_path=tmp_path / "decisions.jsonl")

    start = None
    positions = {}

    # wrap submit to snapshot the position before each gesture command executes
    orig_submit = station.submit

    def submit(cmd):
        nonlocal start
        s = link.snapshot()
        if cmd.action != "arm_takeoff" and start is None:
            start = s
        d = orig_submit(cmd)
        positions[f"{cmd.action}:{cmd.dx},{cmd.dy},{cmd.dz},{cmd.yaw_deg}"] = s
        return d

    station.submit = submit
    log = run(demo_frames(realtime=True), station)

    gestures = [g for g, _ in log]
    assert gestures == ["enter_command_mode", "takeoff", "move_right", "move_forward", "yaw_right",
                        "move_up", "land"], log
    refused = [m for _, m in log if m.startswith("REFUSED")]
    assert not refused, refused

    assert link.wait_for(lambda s: not s.armed, 45), "did not land"
    end = link.snapshot()
    # right 0.5 then forward 0.5 from the post-takeoff point (heading ~north at takeoff)
    assert start is not None
    moved = math.hypot(end.x - start.x, end.y - start.y)
    assert 0.45 < moved < 1.0, f"moved {moved:.2f} m"
    link.close()
