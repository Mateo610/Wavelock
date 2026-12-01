"""End-to-end scenarios against a running ArduPilot SITL (indoor config, no GPS).

    sim/run_sitl.sh &                                   # in another terminal
    WAVELOCK_SITL=tcp:127.0.0.1:5760 pytest -m sitl -s

Scenarios share one SITL instance and run in order: takeoff -> moves -> rejections -> GCS loss lands.
"""

import math
import os
import time

import pytest

from ground.arbiter import Arbiter, Command, Limits
from ground.link import MavLink
from ground.station import Station

URL = os.environ.get("WAVELOCK_SITL")
pytestmark = [pytest.mark.sitl, pytest.mark.skipif(not URL, reason="set WAVELOCK_SITL to run SITL scenarios")]


@pytest.fixture(scope="module")
def station(tmp_path_factory):
    link = MavLink(URL)
    link.connect(timeout=60)
    # wait for the EKF to settle, then give it an origin (no GPS)
    # on the floor the rangefinder reads ~0 m (not "healthy") — just wait for data to arrive
    assert link.wait_for(lambda s: s.rangefinder_m is not None, 60), "no rangefinder data"
    assert link.ensure_origin(60), f"origin not set: {link.statustext[-5:]}"
    st = Station(link, Arbiter(Limits()), log_path=tmp_path_factory.mktemp("logs") / "decisions.jsonl")
    yield st
    link.close()


def alt(s):
    return s.alt


def test_takeoff_to_1m(station):
    link = station.link
    deadline = time.monotonic() + 90
    d = None
    while time.monotonic() < deadline:                # EKF can take a while to accept arming
        d = station.submit(Command(source="pilot_ui", action="arm_takeoff", confirmed=True))
        if d.accepted and link.wait_for(lambda s: s.armed, 3):
            break
        time.sleep(3)
    assert d and d.accepted, d.reason if d else "no decision"
    assert link.wait_for(lambda s: s.armed, 10), f"did not arm: {link.statustext[-5:]}"
    assert link.wait_for(lambda s: abs(alt(s) - 1.0) < 0.2, 30), f"alt {link.snapshot().alt:.2f}"


def _settle(link, secs=6):
    time.sleep(secs)
    return link.snapshot()


def test_box_moves(station):
    link = station.link
    start = _settle(link, 4)
    path = [(0.5, 0.0), (0.0, 0.5), (-0.5, 0.0), (0.0, -0.5)]
    for dx, dy in path:
        d = station.submit(Command(source="voice", action="move", dx=dx, dy=dy))
        assert d.accepted, d.reason
        time.sleep(2.6)                               # > preempt/rate windows, lets it fly
    end = _settle(link, 4)
    err = math.hypot(end.x - start.x, end.y - start.y)
    assert err < 0.35, f"returned {err:.2f} m from start"
    assert abs(end.alt - 1.0) < 0.3


def test_unsafe_requests_refused(station):
    link = station.link
    before = link.snapshot()
    refusals = [
        Command(source="mcp", action="move", dx=5.0),             # "fly into the wall"
        Command(source="voice", action="move", dz=-1.5),          # above the 2 m ceiling
        Command(source="follow", action="move", dx=0.5),          # follow can't send moves
    ]
    for c in refusals:
        time.sleep(0.6)
        d = station.submit(c)
        assert not d.accepted, f"{c.action} from {c.source} should be refused"
    after = _settle(link, 3)
    assert math.hypot(after.x - before.x, after.y - before.y) < 0.3


def test_follow_velocity_clamped(station):
    d = None
    for _ in range(20):                                # 1 s of 20 Hz follow output, too fast on purpose
        d = station.submit(Command(source="follow", action="velocity", vx=3.0))
        time.sleep(0.05)
    assert d.accepted and d.clamped and d.sent["vx"] <= 0.5 + 1e-9
    station.submit(Command(source="follow", action="hold"))


def test_gcs_loss_lands(station):
    """Kill the ground heartbeat in GUIDED: ArduPilot's own failsafe must land the drone."""
    link = station.link
    _settle(link, 3)
    link.stop_heartbeat()
    assert link.wait_for(lambda s: s.mode == "LAND", 15), f"mode {link.snapshot().mode}"
    assert link.wait_for(lambda s: not s.armed, 45), "did not land + disarm"
