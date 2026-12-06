"""Gamepad flights against SITL (no RC receiver simulated): takeoff, LOITER stick flying, soft box,
land, kill, and the worst case: Pablo dies while a stick is held.

    sim/run_sitl.sh &
    WAVELOCK_SITL=tcp:127.0.0.1:5760 pytest -m sitl -s tests/sitl/test_gamepad_flight.py
"""

import math
import os
import time

import pytest

from ground.arbiter import Arbiter, Limits
from ground.gamepad import Frame, GamepadController
from ground.link import MavLink
from ground.station import Station

URL = os.environ.get("WAVELOCK_SITL")
pytestmark = [pytest.mark.sitl, pytest.mark.skipif(not URL, reason="set WAVELOCK_SITL to run SITL scenarios")]
HZ = 20


@pytest.fixture(scope="module")
def rig(tmp_path_factory):
    link = MavLink(URL)
    link.connect(timeout=60)
    assert link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    assert link.ensure_origin(60)
    st = Station(link, Arbiter(Limits()), log_path=tmp_path_factory.mktemp("logs") / "d.jsonl")
    gc = GamepadController(st, runner=lambda fn: fn())        # run takeoff inline in tests
    yield gc, st, link
    link.close()


def hold_buttons(gc, secs, *buttons, **sticks):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        gc.update(Frame(t=time.monotonic(), buttons=frozenset(buttons), **sticks))
        time.sleep(1 / HZ)


def tap(gc, button):
    hold_buttons(gc, 0.1, button)
    hold_buttons(gc, 0.1)


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def takeoff(gc, link):
    assert link.wait_for(lambda s: s.prearm_ok, 120), f"not ready: {link.statustext[-3:]}"
    hold_buttons(gc, 1.7, "a")
    assert link.wait_for(lambda s: s.armed and s.mode == "GUIDED", 10), gc.events[-3:]
    assert link.wait_for(lambda s: abs(s.alt - 1.0) < 0.2, 20)
    time.sleep(2)


def test_takeoff_by_holding_x(rig):
    gc, st, link = rig
    takeoff(gc, link)


def test_manual_forward_then_let_go_holds_position(rig):
    gc, st, link = rig
    tap(gc, "y")
    assert st.manual_active and link.wait_for(lambda s: s.mode == "LOITER", 3), gc.events[-2:]
    s0 = link.snapshot()
    hold_buttons(gc, 3.0, ry=-0.9)                            # right stick up = forward
    s1 = link.snapshot()
    yaw = math.radians(s0.yaw_deg)
    fwd = (s1.x - s0.x) * math.cos(yaw) + (s1.y - s0.y) * math.sin(yaw)
    assert fwd > 0.3, f"moved {fwd:.2f} m forward"
    hold_buttons(gc, 3.0)                                     # let go: LOITER brakes
    a = link.snapshot()
    hold_buttons(gc, 3.0)
    b = link.snapshot()
    held = dist((a.x, a.y), (b.x, b.y))
    print(f"\nposition creep with sticks centred: {held:.2f} m / 3 s")
    assert held < 0.3, "should hold position with sticks centred (flow-only LOITER creeps a little)"
    assert abs(b.alt - s0.alt) < 0.2


def test_climb_and_yaw(rig):
    gc, st, link = rig
    a0 = link.snapshot().alt
    hold_buttons(gc, 1.5, ly=-1.0)                            # left stick up = climb
    hold_buttons(gc, 1.5)
    assert link.snapshot().alt > a0 + 0.2
    hold_buttons(gc, 6.0, ly=-1.0)                            # keep climbing: soft ceiling at 1.5 m
    top = link.snapshot().alt
    print(f"\nmanual climb topped out at {top:.2f} m")
    assert top < 1.7, "LOITER should stop at the fence soft ceiling (FENCE_ALT_MAX - FENCE_MARGIN)"
    y0 = link.snapshot().yaw_deg
    hold_buttons(gc, 1.0, lx=1.0)                             # yaw right for 1 s
    hold_buttons(gc, 1.0)
    dyaw = (link.snapshot().yaw_deg - y0 + 540) % 360 - 180
    print(f"\nyaw right for 1 s: {dyaw:+.0f} deg")
    assert 15 < dyaw < 90, f"yawed {dyaw:.0f} deg"
    hold_buttons(gc, 1.5, ly=1.0)                             # back down a bit
    hold_buttons(gc, 1.0)


def test_soft_box_stops_at_the_edge(rig):
    gc, st, link = rig
    center = st.takeoff_xy
    hold_buttons(gc, 14.0, ry=-1.0)                           # push forward the whole time
    hold_buttons(gc, 2.0)
    s = link.snapshot()
    d = max(abs(s.x - center[0]), abs(s.y - center[1]))
    assert d < 2.5, f"left the 2 m box: {d:.2f} m"
    assert d > 1.0, "should have flown toward the edge"


def test_triangle_hands_back_to_guided_and_o_lands(rig):
    gc, st, link = rig
    tap(gc, "y")
    assert not st.manual_active and link.wait_for(lambda s: s.mode == "GUIDED", 3)
    tap(gc, "b")
    assert link.wait_for(lambda s: not s.armed, 30), f"did not land: {link.statustext[-3:]}"


def test_kill_stops_spinning_motors(rig):
    gc, st, link = rig
    assert link.wait_for(lambda s: s.prearm_ok, 60)
    link.set_mode("ALT_HOLD")
    assert link.wait_for(lambda s: s.mode == "ALT_HOLD", 3)
    link.rc_throttle(1000)
    time.sleep(1)
    link.arm()
    assert link.wait_for(lambda s: s.armed, 5), link.statustext[-3:]
    link.rc_throttle(0)
    t0 = time.monotonic()
    hold_buttons(gc, 0.2, "leftshoulder", "rightshoulder")
    assert link.wait_for(lambda s: not s.armed, 2)
    assert time.monotonic() - t0 < 1.5
    hold_buttons(gc, 0.2)


def test_pablo_dies_with_stick_held_lands_nearby(rig):
    """Worst case: Pablo freezes mid-stick. Sticks freeze at their last value (no receiver), the GCS
    failsafe fires after FS_GCS_TIMEOUT and lands. LOITER limits how far a frozen stick can carry it."""
    gc, st, link = rig
    time.sleep(3)
    takeoff(gc, link)
    tap(gc, "y")
    assert st.manual_active
    hold_buttons(gc, 1.0, ry=-1.0)                            # full forward...
    s0 = link.snapshot()
    link.stop_heartbeat()                     # ...and Pablo dies (heartbeat + stick keepalive stop)
    assert link.wait_for(lambda s: s.mode == "LAND", 8), f"no failsafe: {link.snapshot().mode}"
    assert link.wait_for(lambda s: not s.armed, 30), "did not land/disarm"
    s1 = link.snapshot()
    drift = dist((s0.x, s0.y), (s1.x, s1.y))
    print(f"\ndrift after Pablo died with full stick: {drift:.2f} m")
    assert drift < 2.0, f"drifted {drift:.2f} m"
