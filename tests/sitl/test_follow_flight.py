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


def attach(st, link, people, **cam_kw):
    cam = VirtualCamera(link, people, **cam_kw)
    st.behaviors = BehaviorRunner(st, cam)
    return cam


RED, BLUE, GREEN = (40, 40, 200), (200, 80, 30), (60, 160, 60)


def watch(st, seconds, every=0.1):
    """Record (state, locked track id) over time."""
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        out.append((st.behaviors.status.state, st.behaviors.status.track_id))
        time.sleep(every)
    return out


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
    assert link.wait_for(lambda s: st.behaviors.status.state == "lost", 12), st.behaviors.status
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


def test_someone_walks_between_us_and_we_keep_following_the_right_person(rig):
    """Sam (blue) walks across between the drone and Andy (red), hiding him for a moment."""
    st, link = rig
    takeoff(st, link)
    at = frame(link)
    andy = at(2.6, 0.0)
    s0, s1 = at(1.3, -2.6), at(1.3, 2.6)

    def sam_path(t):                                     # waits 5 s off to the side, crosses in 6 s
        k = min(1.0, max(0.0, (t - 5) / 6))
        return (s0[0] + k * (s1[0] - s0[0]), s0[1] + k * (s1[1] - s0[1]))

    cam = attach(st, link, [VirtualPerson("andy", lambda t: andy, shirt=RED),
                            VirtualPerson("sam", sam_path, shirt=BLUE)], face_range_m=0.0)
    assert st.submit(Command(source="voice", action="follow")).accepted
    assert link.wait_for(lambda s: st.behaviors.status.state == "following", 5)
    time.sleep(3)
    locked = st.behaviors.status.track_id
    states = watch(st, 11)                               # the crossing and after
    d, brg = truth(link, cam.positions()["andy"])
    hidden = sum(state == "reacquiring" for state, _ in states) / 10
    print(f"\ncrossing: still on track {st.behaviors.status.track_id} (was {locked}); "
          f"hidden ~{hidden:.1f} s; Andy at {d:.2f} m, bearing {brg:.1f} deg")
    assert st.behaviors.status.state == "following" and st.behaviors.status.track_id == locked
    assert {tid for _, tid in states if tid is not None} == {locked}, "switched to someone else"
    assert 1.5 < d < 2.6 and abs(brg) < 12
    st.submit(Command(source="voice", action="stop_follow"))
    land(st, link)


def test_person_goes_behind_the_bookshelf_and_comes_back(rig):
    st, link = rig
    takeoff(st, link)
    at = frame(link)
    shelf = (at(3.0, 0.1), at(3.0, 1.5))                  # a tall bookshelf, side-on to us
    a, b, c = at(2.6, -0.3), at(3.7, 0.8), at(3.0, 2.1)   # stand, behind the shelf, out the other side
    sam = at(2.2, -1.9)                                    # someone else in view the whole time

    def andy(t):
        def lerp(p, q, k):
            return (p[0] + k * (q[0] - p[0]), p[1] + k * (q[1] - p[1]))
        if t < 5:
            return a
        if t < 7:
            return lerp(a, b, (t - 5) / 2)
        if t < 7.5:
            return b
        return lerp(b, c, min(1.0, (t - 7.5) / 2))

    cam = attach(st, link, [VirtualPerson("andy", andy, shirt=RED),
                            VirtualPerson("sam", lambda t: sam, shirt=BLUE)],
                 face_range_m=0.0, occluders=[shelf])
    assert st.submit(Command(source="voice", action="follow")).accepted
    assert link.wait_for(lambda s: st.behaviors.status.state == "following", 5)
    locked = st.behaviors.status.track_id
    states = watch(st, 14)
    d, brg = truth(link, cam.positions()["andy"])
    tr = st.behaviors.tracker.tracks.get(locked)
    hidden = sum(state == "reacquiring" for state, _ in states) / 10
    print(f"\nbookshelf: hidden ~{hidden:.1f} s, re-identified {tr.reidentified if tr else '?'}x; "
          f"Andy at {d:.2f} m, bearing {brg:.1f} deg; events {st.behaviors.events[-3:]}")
    assert hidden > 1.0, "the shelf never hid him (scenario broken)"
    assert "lost" not in {state for state, _ in states}
    assert {tid for _, tid in states if tid is not None} == {locked}, "locked onto Sam while Andy was hidden"
    assert st.behaviors.status.state == "following" and abs(brg) < 15
    st.submit(Command(source="voice", action="stop_follow"))
    land(st, link)


def test_goto_andy_flies_up_to_people_to_read_faces(rig):
    """Faces only read within 2.3 m (like the real camera): Sam is first, Andy is off to the right."""
    st, link = rig
    takeoff(st, link)
    at = frame(link)
    sam, andy = at(3.3, -0.4), at(1.2, 3.4)
    cam = attach(st, link, [VirtualPerson("sam", lambda t: sam, shirt=BLUE),
                            VirtualPerson("andy", lambda t: andy, shirt=RED)], face_range_m=2.3)
    assert st.submit(Command(source="voice", action="goto_person", target="andy")).accepted
    assert link.wait_for(lambda s: st.behaviors.status.state in ("arrived", "lost"), 70), st.behaviors.status
    d, brg = truth(link, cam.positions()["andy"])
    ev = st.behaviors.events
    print(f"\ngoto with face range: {st.behaviors.status.state}; Andy at {d:.2f} m, bearing {brg:.1f} deg")
    print("  " + "\n  ".join(ev[-8:]))
    assert st.behaviors.status.state == "arrived"
    assert any("that's sam" in e for e in ev), "never checked Sam"
    assert 1.6 < d < 2.5 and abs(brg) < 12
    land(st, link)


def test_raise_a_hand_and_the_drone_follows_you(rig):
    """Two people in view, nobody has said anything. Sam raises a hand for 2 s: the drone locks onto Sam."""
    st, link = rig
    takeoff(st, link)
    at = frame(link)
    andy, sam = at(2.7, -0.9), at(2.7, 0.9)
    cam = attach(st, link, [VirtualPerson("andy", lambda t: andy, shirt=RED),
                            VirtualPerson("sam", lambda t: sam, shirt=BLUE, raised=lambda t: 3 < t < 5.5)],
                 face_range_m=0.0)
    st.behaviors.watch()
    time.sleep(2.5)
    assert not st.behaviors.active, "started before anyone raised a hand"
    assert link.wait_for(lambda s: st.behaviors.active, 6), st.behaviors.events
    time.sleep(8)
    d, brg = truth(link, cam.positions()["sam"])
    print(f"\nlock-on: {st.behaviors.events[-3:]}; Sam at {d:.2f} m, bearing {brg:.1f} deg")
    assert st.behaviors.status.state == "following" and 1.6 < d < 2.5 and abs(brg) < 10
    st.behaviors.unwatch()
    st.submit(Command(source="voice", action="stop_follow"))
    land(st, link)


def _angle_around(link, centre):
    s = link.snapshot()
    return math.degrees(math.atan2(s.y - centre[1], s.x - centre[0]))


def test_orbit_a_full_circle_in_a_big_room(rig):
    st, link = rig
    takeoff(st, link)
    st.arbiter.limits.box_half_xy_m = 4.5                 # a bigger room than the default 2 m box
    try:
        at = frame(link)
        andy = at(2.0, 0.0)
        attach(st, link, [VirtualPerson("andy", lambda t: andy, shirt=RED)], face_range_m=0.0)
        st.behaviors.orbit_max_s = 90
        assert st.submit(Command(source="voice", action="orbit", target="pilot")).accepted
        swept, prev, dists = 0.0, _angle_around(link, andy), []
        end = time.monotonic() + 95
        while time.monotonic() < end and st.behaviors.status.state != "done":
            time.sleep(0.2)
            a = _angle_around(link, andy)
            swept += (a - prev + 540) % 360 - 180
            prev = a
            if st.behaviors.status.state == "orbiting":
                dists.append(truth(link, andy)[0])
        print(f"\norbit: {st.behaviors.status.detail}; went {swept:.0f} deg around Andy; distance "
              f"{min(dists):.2f}-{max(dists):.2f} m (median {statistics.median(dists):.2f})")
        assert st.behaviors.status.state == "done" and "full circle" in st.behaviors.status.detail
        assert abs(swept) > 300
        assert 1.5 < min(dists) and max(dists) < 2.6
    finally:
        st.arbiter.limits.box_half_xy_m = 2.0
    land(st, link)


def test_orbit_in_the_normal_box_sweeps_back_and_forth(rig):
    st, link = rig
    takeoff(st, link)
    centre = st.takeoff_xy
    at = frame(link)
    andy = at(2.0, 0.0)
    attach(st, link, [VirtualPerson("andy", lambda t: andy, shirt=RED)], face_range_m=0.0)
    st.behaviors.orbit_max_s = 30
    st.submit(Command(source="voice", action="orbit", target="pilot"))
    worst = 0.0
    end = time.monotonic() + 35
    while time.monotonic() < end and st.behaviors.status.state != "done":
        time.sleep(0.2)
        s = link.snapshot()
        worst = max(worst, abs(s.x - centre[0]), abs(s.y - centre[1]))
    turns = [e for e in st.behaviors.events if "edge of the safety box" in e]
    print(f"\narc in the box: {len(turns)} turn-backs, furthest {worst:.2f} m from takeoff (box 2.0)")
    assert turns and worst < 2.2
    land(st, link)
