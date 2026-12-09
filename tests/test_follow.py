"""Follow: distance/bearing geometry, controller decisions, tracker identity, behaviour runner logic."""

import math
import time

import pytest

from ground.arbiter import Command, VehicleState
from ground.follow import BehaviorRunner, CameraModel, Detection, FollowController, Perception, Tracker
from ground.follow.controller import bearing_deg, distance_m
from ground.follow.virtual import project
from ground.station import Station

CAM = CameraModel()


# ------------------------------------------------------------------ geometry
@pytest.mark.parametrize("dist", [1.2, 1.6, 2.0, 2.5, 3.5, 5.0])
@pytest.mark.parametrize("alt", [0.6, 1.0, 1.4])
def test_distance_recovered_from_projection(dist, alt):
    det = project((dist, 0.0), 1.7, 0.45, (0.0, 0.0), 0.0, alt, CAM)
    assert det is not None
    est = distance_m(det, CAM, alt)
    assert est is not None and est == pytest.approx(dist, rel=0.03), (dist, alt, det)


def test_feet_cut_off_at_follow_distance_still_ranges():
    det = project((2.0, 0.0), 1.7, 0.45, (0, 0), 0.0, 1.0, CAM)
    assert det.y + det.h >= 0.99                   # the whole reason we don't use box height
    assert distance_m(det, CAM, 1.0) == pytest.approx(2.0, rel=0.03)


def test_too_close_to_range_returns_none():
    det = Detection(x=0.3, y=0.0, w=0.4, h=1.0, score=0.9)   # fills the frame top to bottom
    assert distance_m(det, CAM, 1.0) is None


@pytest.mark.parametrize("right", [-1.5, -0.5, 0.0, 0.7, 1.5])
def test_bearing_recovered(right):
    det = project((2.5, right), 1.7, 0.45, (0, 0), 0.0, 1.0, CAM)
    assert bearing_deg(det, CAM) == pytest.approx(math.degrees(math.atan2(right, 2.5)), abs=1.5)


def test_projection_respects_heading():
    # person due east, drone facing east (yaw 90): dead ahead
    det = project((0.0, 2.5), 1.7, 0.45, (0, 0), 90.0, 1.0, CAM)
    assert abs(bearing_deg(det, CAM)) < 1.0
    assert project((0.0, -2.5), 1.7, 0.45, (0, 0), 90.0, 1.0, CAM) is None      # behind


# ------------------------------------------------------------------ controller
def settle(ctl, det, alt=1.0, n=20):
    for _ in range(n):
        out = ctl.step(det, alt)
    return out


def test_far_person_drive_forward_near_person_back_off():
    far = settle(FollowController(), project((3.5, 0.0), 1.7, 0.45, (0, 0), 0, 1.0, CAM))
    near = settle(FollowController(), project((1.2, 0.0), 1.7, 0.45, (0, 0), 0, 1.0, CAM))
    at = settle(FollowController(), project((2.0, 0.0), 1.7, 0.45, (0, 0), 0, 1.0, CAM))
    assert far.vx > 0.2 and near.vx < -0.1 and at.vx == pytest.approx(0, abs=0.01)


def test_off_centre_turns_first():
    out = settle(FollowController(), project((2.5, 2.0), 1.7, 0.45, (0, 0), 0, 1.0, CAM))   # ~39 deg right
    assert out.yaw_rate > 20 and out.vx <= 0


def test_unrangeable_close_person_backs_off():
    out = settle(FollowController(), Detection(x=0.3, y=0.0, w=0.4, h=1.0, score=0.9))
    assert out.vx < 0 and out.distance_m is None


def test_outputs_respect_arbiter_limits():
    out = settle(FollowController(), project((6.0, 3.0), 1.7, 0.45, (0, 0), 0, 1.0, CAM))
    assert abs(out.vx) <= 0.5 and abs(out.yaw_rate) <= 60


# ------------------------------------------------------------------ tracker
def det_at(cx, h=0.5, name=None):
    return Detection(x=cx - 0.05, y=0.3, w=0.1, h=h, score=0.9, name=name)


def test_tracker_keeps_id_while_person_moves():
    tr = Tracker()
    ids = set()
    for i in range(20):
        (t,) = tr.update([det_at(0.3 + 0.01 * i)], t=i * 0.1)
        ids.add(t.id)
    assert ids == {1}


def test_tracker_separates_two_people_and_expires_lost_ones():
    tr = Tracker(max_age_s=0.5)
    tr.update([det_at(0.2), det_at(0.8)], 0.0)
    a, b = tr.update([det_at(0.21), det_at(0.79)], 0.1)
    assert {a.id, b.id} == {1, 2}
    tr.update([det_at(0.22)], 0.2)
    tr.update([det_at(0.23)], 0.9)
    assert set(tr.tracks) == {1}


def test_track_identity_needs_two_votes():
    tr = Tracker()
    (t,) = tr.update([det_at(0.5, name="andy")], 0.0)
    assert t.name is None
    (t,) = tr.update([det_at(0.5, name="andy")], 0.1)
    assert t.name == "andy"


# ------------------------------------------------------------------ runner (fake drone)
class FakeLink:
    def __init__(self):
        now = time.monotonic()
        self.state = VehicleState(last_heartbeat_t=now, mode="GUIDED", armed=True, z=-1.0,
                                  flow_quality=200, flow_ok_since=now - 5, rangefinder_m=1.0,
                                  rangefinder_ok=True, origin_set=True)
        self.calls = []
        self.statustext = []

    def snapshot(self):
        self.state.last_heartbeat_t = time.monotonic()
        return self.state.model_copy()

    def __getattr__(self, name):
        def rec(*a, **k):
            self.calls.append((name, a))
        return rec

    def called(self, name):
        return [c for c in self.calls if c[0] == name]


class Script:
    """Perception that returns whatever the test puts in .dets."""
    def __init__(self):
        self.dets = []

    def __call__(self):
        return Perception(t=time.monotonic(), detections=list(self.dets))


@pytest.fixture
def rig(tmp_path):
    link = FakeLink()
    st = Station(link, log_path=tmp_path / "d.jsonl")
    cam = Script()
    st.behaviors = BehaviorRunner(st, cam, hz=50, lost_timeout_s=0.3, acquire_timeout_s=0.3)
    return st, link, cam


def wait_for(pred, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.02)
    return False


def person(dist=2.5, right=0.0, name=None):
    d = project((dist, right), 1.7, 0.45, (0, 0), 0.0, 1.0, CAM)
    d.name = name
    return d


def test_voice_follow_starts_the_behaviour_and_streams_velocity(rig):
    st, link, cam = rig
    cam.dets = [person(3.5)]
    assert st.submit(Command(source="voice", action="follow")).accepted
    assert wait_for(lambda: st.behaviors.status.state == "following")
    assert wait_for(lambda: any(c[1][0] > 0.1 for c in link.called("velocity_body")))   # driving forward
    st.behaviors.stop("test")


def test_lost_person_brakes_then_holds(rig):
    st, link, cam = rig
    cam.dets = [person(2.5)]
    st.submit(Command(source="voice", action="follow"))
    assert wait_for(lambda: st.behaviors.status.state == "following")
    cam.dets = []
    assert wait_for(lambda: st.behaviors.status.state == "lost")
    assert link.called("hold")
    assert not st.behaviors.active


def test_nobody_in_view_gives_up(rig):
    st, link, cam = rig
    st.submit(Command(source="voice", action="follow"))
    assert wait_for(lambda: st.behaviors.status.state == "lost")
    assert "nobody" in st.behaviors.status.detail


def test_hold_from_anyone_stops_the_behaviour(rig):
    st, link, cam = rig
    cam.dets = [person(2.5)]
    st.submit(Command(source="voice", action="follow"))
    assert wait_for(lambda: st.behaviors.active)
    st.submit(Command(source="gesture", action="hold"))
    assert wait_for(lambda: not st.behaviors.active)
    assert st.behaviors.status.state == "stopped"


def test_goto_person_searches_then_approaches_the_named_one(rig):
    st, link, cam = rig
    cam.dets = [person(2.5, -0.5, name="sam")]                 # only the wrong person in view
    st.submit(Command(source="voice", action="goto_person", target="andy"))
    assert wait_for(lambda: any(c[1][3] > 10 for c in link.called("velocity_body")))   # yawing to search
    assert st.behaviors.status.state == "searching"
    cam.dets = [person(2.5, -0.5, name="sam"), person(3.5, 0.3, name="andy")]
    assert wait_for(lambda: st.behaviors.status.state == "following")
    tr = [t for t in st.behaviors.status.tracks if t.id == st.behaviors.status.track_id][0]
    assert tr.name == "andy"
    st.behaviors.stop("test")


def test_goto_person_arrives_and_holds(rig):
    st, link, cam = rig
    st.behaviors.arrive_hold_s = 0.2
    cam.dets = [person(2.0, 0.0, name="andy")]
    st.submit(Command(source="voice", action="goto_person", target="andy"))
    assert wait_for(lambda: st.behaviors.status.state == "arrived")
    assert link.called("hold")


def test_follow_without_a_camera_is_reported(tmp_path):
    st = Station(FakeLink(), log_path=tmp_path / "d.jsonl")
    st.submit(Command(source="voice", action="follow"))
    assert st.last_execution[0] is False and "no camera" in st.last_execution[1]


def test_kill_stops_the_behaviour(rig):
    st, link, cam = rig
    cam.dets = [person(2.5)]
    st.submit(Command(source="voice", action="follow"))
    assert wait_for(lambda: st.behaviors.active)
    st.kill()
    assert wait_for(lambda: not st.behaviors.active)


# ------------------------------------------------------------------ camera perception (no model needed)
class FakeSource:
    def __init__(self, fps=30):
        import numpy as np

        self.np = np
        self.period = 1 / fps
        self.live = True

    def open(self):
        return self

    def close(self):
        pass

    def read(self):
        time.sleep(self.period)
        if not self.live:
            return False, None
        return True, self.np.zeros((720, 1280, 3), dtype="uint8")


class CountingDetector:
    def __init__(self):
        self.calls = 0

    def detect(self, frame, t):
        self.calls += 1
        return [Detection(x=0.4, y=0.2, w=0.2, h=0.7, score=0.9)]


def test_camera_perception_runs_each_frame_through_the_detector_once():
    pytest.importorskip("numpy")
    from ground.follow.camera import CameraPerception

    det = CountingDetector()
    cam = CameraPerception(FakeSource(fps=20), det).start()
    try:
        assert wait_for(lambda: cam.latest()[0] is not None)
        seen = set()
        for _ in range(30):                       # two consumers (follow loop + UI) polling fast
            a, b = cam(), cam()
            assert a is b                          # same frame -> same cached result
            seen.add(a.t)
            time.sleep(0.01)
        assert det.calls == len(seen)
        cam.source.live = False                    # video stops -> nobody is "seen" after 0.5 s
        time.sleep(0.7)
        assert cam().detections == []
    finally:
        cam.close()


def test_overlay_draws_boxes_and_status():
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    from ground.follow.live import draw
    from ground.follow.runner import Status

    frame = np.zeros((720, 1280, 3), dtype="uint8")
    d = Detection(x=0.4, y=0.2, w=0.2, h=0.7, score=0.9)
    tr = Tracker().update([d], 0.0)
    status = Status(state="following", behavior="follow", track_id=tr[0].id, distance_m=2.1, tracks=tr)
    out = draw(frame, Perception(t=0.0, detections=[d], frame=frame), status, 29.5)
    assert out.shape == (720, 1280, 3) and out.any()


def test_follow_a_named_person_ignores_the_bigger_stranger(rig):
    st, link, cam = rig
    cam.dets = [Detection(x=0.2, y=0.1, w=0.3, h=0.85, score=0.9),                  # big, unnamed
                Detection(x=0.65, y=0.25, w=0.08, h=0.7, score=0.9, name="andy")]
    st.submit(Command(source="voice", action="follow", target="Andy"))             # capitalised by Whisper
    assert wait_for(lambda: st.behaviors.status.state == "following")
    locked = [t for t in st.behaviors.status.tracks if t.id == st.behaviors.status.track_id][0]
    assert locked.name == "andy" and locked.det.x == pytest.approx(0.65)
    assert st.behaviors.status.target == "andy"
    st.behaviors.stop("test")


def test_follow_named_person_not_in_view_says_who(rig):
    st, link, cam = rig
    cam.dets = [Detection(x=0.4, y=0.1, w=0.2, h=0.85, score=0.9)]
    st.submit(Command(source="voice", action="follow", target="sam"))
    assert wait_for(lambda: st.behaviors.status.state == "lost")
    assert st.behaviors.status.detail == "sam not in view"
