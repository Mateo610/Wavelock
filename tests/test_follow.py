"""Follow: distance/bearing geometry, controller decisions, tracker identity, behaviour runner logic."""

import math
import time

import numpy as np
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
    assert wait_for(lambda: not st.behaviors.active)
    assert link.called("hold")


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
    assert st.behaviors.status.detail.startswith("sam not in view")


# ------------------------------------------------------------------ appearance re-ID
from ground.follow.appearance import signature, signature_from_colours, similarity  # noqa: E402

RED, BLUE, JEANS, BLACK = (40, 40, 200), (200, 80, 30), (120, 70, 40), (30, 30, 30)


def dressed(x, colour=RED, pants=JEANS, name=None, maybe=None, seed=None, w=0.1):
    rng = np.random.default_rng(seed)
    return Detection(x=x, y=0.2, w=w, h=0.7, score=0.9, name=name, maybe=maybe,
                     feature=signature_from_colours(colour, pants, rng))


def test_signature_from_real_frames_tells_clothes_apart():
    rng = np.random.default_rng(0)

    def frame_with(shirt, pants, x, w, y=0.1, h=0.8):
        f = np.clip(rng.normal(90, 25, (720, 1280, 3)), 0, 255).astype(np.uint8)     # busy background
        x0, x1 = int(x * 1280), int((x + w) * 1280)
        ys = int((y + 0.12 * h) * 720), int((y + 0.52 * h) * 720), int((y + 0.95 * h) * 720)
        for (a, b), c in (((ys[0], ys[1]), shirt), ((ys[1], ys[2]), pants)):
            f[a:b, x0:x1] = np.clip(np.asarray(c) + rng.normal(0, 12, (b - a, x1 - x0, 3)), 0, 255)
        return f, Detection(x=x, y=y, w=w, h=h, score=0.9)

    a = signature(*frame_with(RED, JEANS, 0.2, 0.15))
    a2 = signature(*frame_with(RED, JEANS, 0.6, 0.08, y=0.3, h=0.5))      # same clothes, further away
    b = signature(*frame_with(BLUE, BLACK, 0.4, 0.12))
    assert similarity(a, a2) > 0.85 and similarity(a, b) < 0.2


def test_crossing_people_do_not_swap_ids():
    tr = Tracker()
    t = 0.0
    a_id = b_id = None
    for k in range(21):                       # red walks right, blue walks left, they pass at x≈0.45
        t += 0.1
        xa, xb = 0.25 + 0.02 * k, 0.65 - 0.02 * k
        da, db = dressed(xa, RED, seed=k), dressed(xb, BLUE, seed=100 + k)
        tracks = tr.update([da, db], t)
        a = next(tk for tk in tracks if tk.det is da)
        b = next(tk for tk in tracks if tk.det is db)
        a_id, b_id = a_id or a.id, b_id or b.id
        assert (a.id, b.id) == (a_id, b_id), f"swapped at step {k}"


def test_without_clothes_info_crossing_can_swap():
    """Why appearance matters: the same crossing with boxes only."""
    tr = Tracker()
    swapped = False
    ids = None
    for k in range(21):
        xa, xb = 0.25 + 0.02 * k, 0.65 - 0.02 * k
        da = Detection(x=xa, y=0.2, w=0.1, h=0.7, score=0.9)
        db = Detection(x=xb, y=0.2, w=0.1, h=0.7, score=0.9)
        tracks = tr.update([da, db], 0.1 * k)
        cur = (next(tk.id for tk in tracks if tk.det is da), next(tk.id for tk in tracks if tk.det is db))
        ids = ids or cur
        swapped |= cur != ids
    assert swapped


def test_person_back_from_behind_the_couch_gets_their_id_and_name_back():
    tr = Tracker(max_age_s=0.5)
    for k in range(4):
        (a,) = tr.update([dressed(0.3, RED, name="andy", seed=k)], 0.1 * k)
    assert a.name == "andy"
    for k in range(4, 34):                    # 3 s gone
        tr.update([], 0.1 * k)
    tracks = tr.update([dressed(0.6, RED, seed=99)], 3.5)       # reappears elsewhere, no face
    assert tracks[0].id == a.id and tracks[0].name == "andy" and tracks[0].reidentified == 1


def test_a_different_person_appearing_is_not_mistaken_for_the_lost_one():
    tr = Tracker(max_age_s=0.5)
    for k in range(4):
        (a,) = tr.update([dressed(0.3, RED, name="andy", seed=k)], 0.1 * k)
    tr.update([], 1.5)
    (b,) = tr.update([dressed(0.6, BLUE, seed=5)], 2.0)
    assert b.id != a.id and b.name is None


def test_two_lookalikes_lost_means_no_guess():
    tr = Tracker(max_age_s=0.5)
    tr.update([dressed(0.2, RED, seed=1), dressed(0.6, RED, seed=2)], 0.0)
    tr.update([dressed(0.2, RED, seed=3), dressed(0.6, RED, seed=4)], 0.1)
    tr.update([], 1.0)
    (c,) = tr.update([dressed(0.4, RED, seed=5)], 1.2)
    assert c.reidentified == 0                # both left wearing red: can't tell which came back


def test_pilot_confirm_and_reject_override_face_votes():
    tr = Tracker()
    for k in range(3):
        (a,) = tr.update([dressed(0.3, RED, maybe=("andy", 0.4), seed=k)], 0.1 * k)
    assert a.name is None and a.maybe == "andy"
    tr.reject(a.id, "andy")
    assert a.maybe is None
    tr.confirm(a.id, "andy")
    assert a.name == "andy"


# ------------------------------------------------------------------ runner: reacquire, ask, land
class Feed:
    """Perception with a frame, for runner tests."""
    def __init__(self):
        self.dets = []
        self.frame = np.zeros((90, 160, 3), np.uint8)

    def __call__(self):
        return Perception(t=time.monotonic(), detections=[Detection(**{**d.__dict__}) for d in self.dets],
                          frame=self.frame)


@pytest.fixture
def rig2(tmp_path):
    link = FakeLink()
    st = Station(link, log_path=tmp_path / "d.jsonl")
    st.takeoff_xy = (0.0, 0.0)
    feed = Feed()
    st.behaviors = BehaviorRunner(st, feed, hz=50, lost_timeout_s=1.0, acquire_timeout_s=0.5,
                                  ask_timeout_s=1.0, land_after_lost_s=0.4)
    return st, link, feed


def test_follow_survives_a_short_occlusion(rig2):
    st, link, feed = rig2
    feed.dets = [dressed(0.45, RED, seed=1, w=0.12)]
    st.submit(Command(source="voice", action="follow"))
    assert wait_for(lambda: st.behaviors.status.state == "following")
    tid = st.behaviors.status.track_id
    feed.dets = []
    assert wait_for(lambda: st.behaviors.status.state == "reacquiring")
    time.sleep(0.4)
    feed.dets = [dressed(0.5, RED, seed=2, w=0.12)]
    assert wait_for(lambda: st.behaviors.status.state == "following")
    assert st.behaviors.status.track_id == tid
    st.behaviors.stop("test")


def test_lost_then_lands_if_nobody_takes_over(rig2):
    st, link, feed = rig2
    feed.dets = [dressed(0.45, RED, seed=1, w=0.12)]
    st.submit(Command(source="voice", action="follow"))
    assert wait_for(lambda: st.behaviors.status.state == "following")
    feed.dets = []
    assert wait_for(lambda: st.behaviors.status.state == "lost")
    assert "landing in" in st.behaviors.status.detail
    assert wait_for(lambda: link.called("land"), 2.0)


def test_lost_does_not_land_if_the_pilot_acted(rig2):
    st, link, feed = rig2
    feed.dets = [dressed(0.45, RED, seed=1, w=0.12)]
    st.submit(Command(source="voice", action="follow"))
    assert wait_for(lambda: st.behaviors.status.state == "following")
    feed.dets = []
    assert wait_for(lambda: st.behaviors.status.state == "lost")
    st.takeoff_xy = (0.0, 0.0)
    time.sleep(0.05)
    st.submit(Command(source="voice", action="yaw", yaw_deg=30))
    time.sleep(0.8)
    assert not link.called("land")


def test_maybe_andy_asks_and_yes_goes_to_him(rig2):
    st, link, feed = rig2
    feed.dets = [dressed(0.5, RED, maybe=("andy", 0.41), seed=1)]
    st.submit(Command(source="voice", action="goto_person", target="andy"))
    assert wait_for(lambda: st.behaviors.status.question is not None)
    q = st.behaviors.status.question
    assert q["name"] == "andy" and q["score"] == 0.41 and st.behaviors.status.state == "asking"
    assert st.behaviors.question_crop is not None
    n = len(link.called("velocity_body"))
    time.sleep(0.2)
    assert all(c[1][0] == 0 and c[1][3] == 0 for c in link.called("velocity_body")[n:])   # holds still
    assert st.behaviors.answer(True)
    assert wait_for(lambda: st.behaviors.status.state == "following")
    assert st.behaviors.status.track_id == q["track_id"] and st.behaviors.status.question is None
    st.behaviors.stop("test")


def test_maybe_andy_no_answer_means_dont_approach(rig2):
    st, link, feed = rig2
    feed.dets = [dressed(0.5, RED, maybe=("andy", 0.38), seed=1)]
    st.submit(Command(source="voice", action="goto_person", target="andy"))
    assert wait_for(lambda: st.behaviors.status.question is not None)
    assert wait_for(lambda: st.behaviors.status.question is None, 2.5)       # timed out
    assert st.behaviors.status.state in ("searching", "lost")
    assert not any(c[1][0] > 0 for c in link.called("velocity_body"))       # never drove toward him
    st.behaviors.stop("test")


def test_maybe_andy_no_keeps_searching(rig2):
    st, link, feed = rig2
    feed.dets = [dressed(0.5, RED, maybe=("andy", 0.38), seed=1)]
    st.submit(Command(source="voice", action="goto_person", target="andy"))
    assert wait_for(lambda: st.behaviors.status.question is not None)
    st.behaviors.answer(False)
    assert wait_for(lambda: st.behaviors.status.state == "searching")
    assert st.behaviors.status.question is None
    st.behaviors.stop("test")


def test_goto_flies_up_to_an_unknown_person_to_read_their_face(rig2):
    st, link, feed = rig2
    far = dressed(0.47, RED, seed=1, w=0.05)
    far.h, far.y = 0.35, 0.35                                   # small: too far for a face
    feed.dets = [far]
    st.submit(Command(source="voice", action="goto_person", target="andy"))
    assert wait_for(lambda: st.behaviors.status.state == "checking")
    assert wait_for(lambda: any(c[1][0] > 0.1 for c in link.called("velocity_body")))   # drives toward them
    close = dressed(0.45, RED, seed=2, w=0.12, name="andy")                              # close: face reads
    feed.dets = [close]
    assert wait_for(lambda: st.behaviors.status.state == "following")
    assert any("checking track" in e for e in st.behaviors.events)
    st.behaviors.stop("test")


def test_goto_moves_on_when_the_checked_person_is_someone_else(rig2):
    st, link, feed = rig2
    feed.dets = [dressed(0.45, BLUE, seed=1, w=0.12)]
    st.submit(Command(source="voice", action="goto_person", target="andy"))
    assert wait_for(lambda: st.behaviors.status.state == "checking")
    feed.dets = [dressed(0.45, BLUE, seed=2, w=0.12, name="sam")]
    assert wait_for(lambda: st.behaviors.status.state == "searching")
    assert any("that's sam" in e for e in st.behaviors.events)
    st.behaviors.stop("test")


# ------------------------------------------------------------------ raise a hand to lock on
from types import SimpleNamespace  # noqa: E402

from ground.follow.pose import arm_raised  # noqa: E402


def pose(wrist_y=0.6, elbow_y=0.45, vis=0.9, nose_y=0.15, shoulder_y=0.3):
    lm = [SimpleNamespace(x=0.5, y=0.5, visibility=0.9) for _ in range(33)]
    lm[0] = SimpleNamespace(x=0.5, y=nose_y, visibility=0.9)
    lm[11] = SimpleNamespace(x=0.4, y=shoulder_y, visibility=0.9)
    lm[12] = SimpleNamespace(x=0.6, y=shoulder_y, visibility=0.9)
    lm[14] = SimpleNamespace(x=0.65, y=elbow_y, visibility=vis)
    lm[16] = SimpleNamespace(x=0.7, y=wrist_y, visibility=vis)
    return lm


@pytest.mark.parametrize("kw,up", [
    ({}, False),                                         # arms down
    ({"wrist_y": 0.02, "elbow_y": 0.12}, True),          # right hand above the head
    ({"wrist_y": 0.02, "elbow_y": 0.12, "vis": 0.2}, False),   # can't see it: don't guess
    ({"wrist_y": 0.2, "elbow_y": 0.35}, False),          # waving at shoulder height: not the lock-on
    ({"wrist_y": 0.05, "elbow_y": 0.4}, False),          # wrist up but elbow down (odd/occluded)
])
def test_arm_raised(kw, up):
    assert arm_raised(pose(**kw)) is up


def test_hand_up_time_forgives_a_dropped_frame():
    tr = Tracker()
    t, k = 0.0, 0
    for k in range(10):
        t = 0.1 * k
        raised = None if k == 5 else (k != 6)              # one unchecked frame, one missed detection
        (trk,) = tr.update([Detection(x=0.4, y=0.2, w=0.1, h=0.7, score=0.9, raised=raised)], t)
    assert trk.raised_for(t) == pytest.approx(0.9)
    for k in range(10, 16):
        (trk,) = tr.update([Detection(x=0.4, y=0.2, w=0.1, h=0.7, score=0.9, raised=False)], 0.1 * k)
    assert trk.raised_for(1.5) == 0


def test_raising_a_hand_locks_on_to_that_person(rig2):
    st, link, feed = rig2
    st.behaviors.wave_hold_s = 0.5
    big = dressed(0.15, BLUE, seed=1, w=0.25)
    small = dressed(0.6, RED, seed=2, w=0.08)
    feed.dets = [big, small]
    st.behaviors.watch(hz=20)
    time.sleep(0.4)
    assert not st.behaviors.active                          # nobody waved: nothing happens
    small.raised = True
    assert wait_for(lambda: st.behaviors.active and st.behaviors.status.state == "following")
    locked = [t for t in st.behaviors.status.tracks if t.id == st.behaviors.status.track_id][0]
    assert locked.det.x == pytest.approx(0.6)                # the waver, not the bigger person
    assert any("raised a hand: following them" in e for e in st.behaviors.events)
    st.behaviors.unwatch()
    st.behaviors.stop("test")


def test_raising_a_hand_does_nothing_on_the_ground(rig2):
    st, link, feed = rig2
    link.state.armed, link.state.mode = False, "LOITER"
    st.behaviors.wave_hold_s = 0.3
    feed.dets = [dressed(0.5, RED, seed=1, w=0.1)]
    feed.dets[0].raised = True
    st.behaviors.watch(hz=20)
    assert wait_for(lambda: any("isn't flying" in e for e in st.behaviors.events))
    assert not st.behaviors.active
    st.behaviors.unwatch()


def test_follow_me_prefers_the_person_with_a_hand_up(rig2):
    st, link, feed = rig2
    big = dressed(0.15, BLUE, seed=1, w=0.25)
    waver = dressed(0.6, RED, seed=2, w=0.08)
    waver.raised = True
    feed.dets = [big, waver]
    st.submit(Command(source="voice", action="follow"))
    assert wait_for(lambda: st.behaviors.status.state == "following")
    locked = [t for t in st.behaviors.status.tracks if t.id == st.behaviors.status.track_id][0]
    assert locked.det.x == pytest.approx(0.6)
    st.behaviors.stop("test")


# ------------------------------------------------------------------ orbit
class Steady:
    """One person straight ahead at 2 m (the orbit distance) on every frame."""
    def __call__(self):
        return Perception(t=time.monotonic(), detections=[person(2.0)])


def orbit_rig(tmp_path, takeoff_xy=(0.0, 0.0)):
    link = FakeLink()
    st = Station(link, log_path=tmp_path / "d.jsonl")
    st.takeoff_xy = takeoff_xy
    st.behaviors = BehaviorRunner(st, Steady(), hz=50)
    return st, link


def test_orbit_slides_sideways_and_turns_to_keep_facing(tmp_path):
    st, link = orbit_rig(tmp_path)
    assert st.submit(Command(source="voice", action="orbit", target="pilot", dy=-1.0)).accepted   # left
    assert wait_for(lambda: st.behaviors.status.state == "orbiting")
    time.sleep(0.3)
    v = link.called("velocity_body")[-1][1]                  # (vx, vy, vz, yaw_rate)
    assert v[1] == pytest.approx(-0.25) and v[3] > 0         # slide left, turn right to keep facing
    st.behaviors.stop("test")


def test_orbit_turns_back_at_the_edge_of_the_safety_box(tmp_path):
    st, link = orbit_rig(tmp_path, takeoff_xy=(0.0, -1.95))  # the box edge is just to our right (east)
    st.submit(Command(source="voice", action="orbit", target="pilot"))
    assert wait_for(lambda: any("edge of the safety box" in e for e in st.behaviors.events))
    time.sleep(0.2)
    assert link.called("velocity_body")[-1][1][1] == pytest.approx(-0.25)   # now sweeping left
    st.behaviors.stop("test")


def test_orbit_ends_on_its_own(tmp_path):
    st, link = orbit_rig(tmp_path)
    st.behaviors.orbit_max_s = 0.5
    st.submit(Command(source="voice", action="orbit", target="pilot"))
    assert wait_for(lambda: st.behaviors.status.state == "done")
    assert "orbit time up" in st.behaviors.status.detail and link.called("hold")


def test_voice_orbit_needs_a_known_person(tmp_path):
    from ground.voice import VoiceController

    vc = VoiceController(names=lambda: ["andy"])
    r = vc.handle("circle around Andie to the left")
    assert r.commands[0].action == "orbit" and r.commands[0].target == "andy" and r.commands[0].dy == -1
    assert vc.handle("orbit Bob").commands == []
