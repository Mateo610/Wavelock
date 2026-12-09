"""Closed-loop follow flights in SITL: virtual people, real follow code, real (simulated) drone.

The virtual camera projects people into the drone's view from its actual SITL pose, so the follow
controller is steering the real flight dynamics. Scored on GROUND TRUTH distance/bearing, not on the
drone's own estimate.

    sim/run_sitl.sh &
    WAVELOCK_SITL=tcp:127.0.0.1:5760 pytest -m sitl -s tests/sitl/test_follow_flight.py
"""

import math
import os
import statistics
import time

import pytest

from ground.arbiter import Arbiter, Command, Limits
from ground.follow import BehaviorRunner
from ground.follow.virtual import VirtualCamera, VirtualPerson
from ground.link import MavLink
from ground.station import Station

URL = os.environ.get("WAVELOCK_SITL")
pytestmark = [pytest.mark.sitl, pytest.mark.skipif(not URL, reason="set WAVELOCK_SITL to run SITL scenarios")]


@pytest.fixture(scope="module")
def rig(tmp_path_factory):
    link = MavLink(URL)
    link.connect(timeout=60)
    assert link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    assert link.ensure_origin(60)
    st = Station(link, Arbiter(Limits()), log_path=tmp_path_factory.mktemp("logs") / "d.jsonl")
    yield st, link
    link.close()


def takeoff(st, link):
    assert link.wait_for(lambda s: s.prearm_ok, 120), link.statustext[-3:]
    d = st.submit(Command(source="pilot_ui", action="arm_takeoff", confirmed=True))
    assert d.accepted and st.last_execution[0], (d.reason, st.last_execution)
    assert link.wait_for(lambda s: abs(s.alt - 1.0) < 0.2, 20)
    time.sleep(2)


def land(st, link):
    st.submit(Command(source="pilot_ui", action="land"))
    assert link.wait_for(lambda s: not s.armed, 40)
    time.sleep(3)


def frame(link):
    """World point helper: positions relative to where the drone is now, in its current heading."""
    s = link.snapshot()
    yaw = math.radians(s.yaw_deg)
    x0, y0 = s.x, s.y

    def at(fwd, right):
        return (x0 + fwd * math.cos(yaw) - right * math.sin(yaw),
                y0 + fwd * math.sin(yaw) + right * math.cos(yaw))
    return at


def truth(link, ne):
    s = link.snapshot()
    dn, de = ne[0] - s.x, ne[1] - s.y
    bearing = math.degrees(math.atan2(de, dn)) - s.yaw_deg
    return math.hypot(dn, de), (bearing + 540) % 360 - 180


def attach(st, link, people):
    cam = VirtualCamera(link, people)
    st.behaviors = BehaviorRunner(st, cam)
    return cam


def test_follow_a_person_walking_sideways(rig):
    st, link = rig
    takeoff(st, link)
    at = frame(link)
    a, b = at(2.8, 0.0), at(2.8, 1.3)

    def walk(t):        # stand 3 s, walk 1.3 m right over 6 s, stand, walk back
        k = 0.0 if t < 3 else min(1.0, (t - 3) / 6) if t < 12 else max(0.0, 1 - (t - 12) / 6)
        return (a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]))

    cam = attach(st, link, [VirtualPerson("andy", walk)])
    assert st.submit(Command(source="voice", action="follow")).accepted
    dists, bearings = [], []
    t_end = time.monotonic() + 20
    while time.monotonic() < t_end:
        time.sleep(0.2)
        if time.monotonic() - cam.t0 > 5:                     # score after the first approach
            d, brg = truth(link, cam.positions()["andy"])
            dists.append(d)
            bearings.append(abs(brg))
    state_before_stop = st.behaviors.status.state
    st.submit(Command(source="voice", action="stop_follow"))
    print(f"\nfollow: distance median {statistics.median(dists):.2f} m (min {min(dists):.2f}, "
          f"max {max(dists):.2f}); |bearing| median {statistics.median(bearings):.1f} deg, "
          f"max {max(bearings):.1f}")
    assert state_before_stop == "following", st.behaviors.events
    assert 1.6 < statistics.median(dists) < 2.5
    assert min(dists) > 1.2, "got too close"
    assert statistics.median(bearings) < 12
    centred = sum(b < 25 for b in bearings) / len(bearings)
    assert centred > 0.9, "person drifted out of the middle of the frame"
    assert not st.behaviors.active


def test_person_disappears_drone_brakes_and_holds(rig):
    st, link = rig
    at = frame(link)
    spot, gone = at(2.5, 0.0), at(-3.0, 0.0)
    cam = attach(st, link, [VirtualPerson("andy", lambda t: spot if t < 4 else gone)])
    st.submit(Command(source="voice", action="follow"))
    assert link.wait_for(lambda s: st.behaviors.status.state == "following", 5)
    assert link.wait_for(lambda s: st.behaviors.status.state == "lost", 8), st.behaviors.status
    time.sleep(1.5)
    p0 = link.snapshot()
    time.sleep(1.0)
    s = link.snapshot()
    speed = math.hypot(s.x - p0.x, s.y - p0.y)            # m over 1 s
    print(f"\nlost: {st.behaviors.status.detail}; mode {s.mode}, speed {speed:.2f} m/s")
    assert s.mode == "GUIDED" and s.armed and speed < 0.15
    assert cam.positions()                     # (keeps the camera referenced)


def test_goto_andy_searches_past_sam_and_arrives(rig):
    st, link = rig
    at = frame(link)
    sam, andy = at(2.5, -1.0), at(-1.0, 2.2)                  # andy is behind-right: needs a search turn
    attach(st, link, [VirtualPerson("sam", lambda t: sam), VirtualPerson("andy", lambda t: andy)])
    assert st.submit(Command(source="voice", action="goto_person", target="andy")).accepted
    assert link.wait_for(lambda s: st.behaviors.status.state in ("arrived", "lost"), 45), st.behaviors.status
    d, brg = truth(link, andy)
    print(f"\ngoto andy: {st.behaviors.status.state} ({st.behaviors.status.detail}); "
          f"true distance {d:.2f} m, bearing {brg:.1f} deg; events {st.behaviors.events[-4:]}")
    assert st.behaviors.status.state == "arrived"
    assert 1.6 < d < 2.4 and abs(brg) < 12
    land(st, link)
