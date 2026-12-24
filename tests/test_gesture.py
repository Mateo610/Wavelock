"""Gesture classifier + engine tests on synthetic MediaPipe-style landmarks."""

import random

import pytest

from ground.arbiter import Arbiter, Limits, VehicleState
from ground.gesture import EngineConfig, GestureEngine, classify, synth_hand

DIRS = ["up", "down", "left", "right"]


# ---------------------------------------------------------------- classifier
@pytest.mark.parametrize("pose", ["open_palm", "fist"])
def test_static_poses(pose):
    p = classify(synth_hand(pose))
    assert p.name == pose and p.confidence > 0.9


@pytest.mark.parametrize("pose,level", [("point", 1), ("vsign", 2), ("three", 3), ("four", 4)])
@pytest.mark.parametrize("direction", DIRS)
def test_directional_poses(pose, level, direction):
    p = classify(synth_hand(pose, direction))
    assert (p.name, p.direction, p.detail.get("level")) == ("steer", direction, level)
    assert p.confidence > 0.9


@pytest.mark.parametrize("direction", DIRS)
def test_thumb_poses(direction):
    p = classify(synth_hand("thumb", direction))
    assert (p.name, p.direction) == ("thumb", direction) and p.confidence > 0.9


def test_two_hands_up_are_forward():
    from ground.gesture.live import detected_control
    e = GestureEngine()
    hands = [synth_hand("point", "up", center=(0.3, 0.5)),
             synth_hand("vsign", "up", center=(0.7, 0.5), handedness="Left")]
    e.update(0.0, hands)
    assert detected_control(e, hands) == "both hands forward L1/R2, yaw right"


def test_palm_and_back_of_hand():
    from ground.gesture.classifier import hand_facing
    palm = synth_hand("open_palm")
    back = synth_hand("open_palm", back=True)
    assert classify(palm).name == "open_palm" and hand_facing(palm) == "palm"
    assert classify(back).name == "steer" and classify(back).detail["facing"] == "back"
    left_back = synth_hand("vsign", "up", handedness="Left", back=True)
    assert classify(left_back).detail.get("facing") == "back"


def test_scale_and_position_invariant():
    for scale in (0.5, 1.0, 2.0):
        for center in ((0.2, 0.3), (0.8, 0.7)):
            p = classify(synth_hand("point", "left", center=center, scale=scale))
            assert (p.name, p.direction, p.detail.get("level")) == ("steer", "left", 1)
            f = classify(synth_hand("vsign", "up", center=center, scale=scale))
            assert (f.name, f.direction, f.detail.get("level")) == ("steer", "up", 2)


def test_noise_misses_are_safe():
    """Under landmark noise the classifier may miss (-> 'none'), but must not report a DIFFERENT gesture."""
    rng = random.Random(7)
    wrong = total = correct = 0
    expected = {"point": ("steer", 1), "vsign": ("steer", 2), "thumb": ("thumb", None)}
    for pose in ("point", "thumb", "vsign"):
        name, level = expected[pose]
        for d in DIRS:
            for _ in range(60):
                h = synth_hand(pose, d, noise=0.005, scale=rng.uniform(0.6, 1.6), rng=rng,
                               center=(rng.uniform(0.3, 0.7), rng.uniform(0.3, 0.7)))
                p = classify(h)
                total += 1
                got_level = p.detail.get("level")
                if (p.name, p.direction) == (name, d) and (level is None or got_level == level):
                    correct += 1
                elif p.name != "none":
                    wrong += 1
    assert correct / total > 0.95
    assert wrong / total < 0.01


def test_wrong_landmark_count_is_none():
    h = synth_hand("fist")
    h.landmarks = h.landmarks[:10]
    assert classify(h).name == "none"


# ---------------------------------------------------------------- engine helpers
FPS = 30


def run(engine, hands_fn, start, secs, armed=True):
    """Feed `secs` of frames at 30 fps; returns (events, end_time)."""
    events, t = [], start
    for _ in range(int(secs * FPS)):
        events += engine.update(t, hands_fn(), armed=armed)
        t += 1 / FPS
    return events, t


def both(pose, d=None):
    return lambda: [synth_hand(pose, d, center=(0.3, 0.5)),
                    synth_hand(pose, d, center=(0.7, 0.5), handedness="Left")]


def one(pose, d=None):
    return lambda: [synth_hand(pose, d)]


def none():
    return lambda: []


# ---------------------------------------------------------------- engine
def test_thumbs_up_is_not_a_command():
    e = GestureEngine()
    ev, _ = run(e, one("thumb", "up"), 0, 1.2)
    assert ev == []


def _vels(events):
    return [x for x in events if x.command and x.command.action == "velocity"]


def test_finger_count_sets_steer_level():
    e = GestureEngine()
    ev, t = run(e, one("vsign", "right"), 0, 1.2)
    vels = _vels(ev)
    assert vels and vels[0].gesture == "move_right_2"
    assert vels[0].command.vy == 0.25 and vels[0].command.source == "gesture" and vels[0].command.confirmed
    assert len(vels) > 1                                   # keeps streaming while the fingers stay up
    stop, _ = run(e, none(), t, 0.6)
    assert any(x.gesture == "steer_stop" and x.command.action == "hold" for x in stop)
    for direction, field, value in (("up", "vz", -0.25), ("down", "vz", 0.25), ("left", "vy", -0.25)):
        e2 = GestureEngine()
        ev, _ = run(e2, one("vsign", direction), 0, 1.0)
        assert getattr(_vels(ev)[0].command, field) == value
    for pose, level, speed in (("point", 1, 0.125), ("three", 3, 0.375), ("four", 4, 0.5)):
        e3 = GestureEngine()
        ev, _ = run(e3, one(pose, "right"), 0, 1.0)
        assert _vels(ev)[0].gesture == f"move_right_{level}" and _vels(ev)[0].command.vy == speed


def both_up(pose, back=False):
    return lambda: [synth_hand(pose, "up", center=(0.3, 0.5), back=back),
                    synth_hand(pose, "up", center=(0.7, 0.5), handedness="Left", back=back)]


def test_forward_and_back_steer():
    e = GestureEngine()
    ev, _ = run(e, both_up("point"), 0, 1.0)
    assert _vels(ev)[0].gesture == "move_forward_1_1" and _vels(ev)[0].command.vx == 0.125
    assert _vels(ev)[0].command.yaw_rate == 0.0
    e2 = GestureEngine()
    ev, _ = run(e2, both_up("four"), 0, 1.0)
    assert _vels(ev)[0].gesture == "move_forward_4_4" and _vels(ev)[0].command.vx == 0.5
    e3 = GestureEngine()
    ev, _ = run(e3, both_up("four", back=True), 0, 1.0)
    assert _vels(ev)[0].gesture == "move_back_4_4" and _vels(ev)[0].command.vx == -0.5
    e4 = GestureEngine()
    ev, _ = run(e4, one("point", "up"), 0, 1.0)
    assert _vels(ev)[0].gesture == "move_up_1"
    e5 = GestureEngine()
    ev, _ = run(e5, one("thumb", "down"), 0, 1.0)
    assert _vels(ev) == []


def test_unequal_two_hand_fingers_yaw_while_moving():
    e = GestureEngine()
    hands = lambda: [synth_hand("four", "up", center=(0.3, 0.5)),
                     synth_hand("point", "up", center=(0.7, 0.5), handedness="Left")]
    ev, _ = run(e, hands, 0, 1.0)
    cmd = _vels(ev)[0].command
    assert _vels(ev)[0].gesture == "move_forward_4_1"
    assert cmd.vx == pytest.approx(0.3125)          # average of 100% and 25%
    assert cmd.yaw_rate == pytest.approx(-45.0)     # more left fingers -> yaw left
    e2 = GestureEngine()
    hands2 = lambda: [synth_hand("point", "up", center=(0.3, 0.5), back=True),
                      synth_hand("three", "up", center=(0.7, 0.5), handedness="Left", back=True)]
    ev, _ = run(e2, hands2, 0, 1.0)
    cmd = _vels(ev)[0].command
    assert _vels(ev)[0].gesture == "move_back_1_3"
    assert cmd.vx == pytest.approx(-0.25)
    assert cmd.yaw_rate == pytest.approx(30.0)      # more right fingers -> yaw right


def test_hold_time_required():
    e = GestureEngine()
    ev, _ = run(e, one("vsign", "right"), 0, 0.5)     # < 0.8 s
    assert ev == []


def test_steer_continues_until_fingers_go_down():
    e = GestureEngine()
    ev, t = run(e, one("vsign", "up"), 0, 3.0)        # held 3 s -> keeps climbing
    vels = _vels(ev)
    assert len(vels) > 5 and all(c.command.vz == -0.25 for c in vels)
    stop, t = run(e, none(), t, 0.6)                  # fingers down -> hold
    assert any(x.gesture == "steer_stop" and x.command.action == "hold" for x in stop)
    ev, _ = run(e, one("vsign", "up"), t, 1.0)
    assert _vels(ev)                                  # climbs again after the fingers come back


def test_short_dropout_does_not_reset_hold():
    e = GestureEngine()
    ev1, t = run(e, one("vsign", "up"), 0, 0.5)
    ev2, t = run(e, none(), t, 0.15)                  # tracking blip < grace
    ev3, t = run(e, one("vsign", "up"), t, 0.4)
    fired = _vels(ev1 + ev2 + ev3)
    assert fired and all(x.command.vz == -0.25 for x in fired)
    assert not any(x.gesture == "steer_stop" for x in ev2)


def test_long_dropout_resets_hold():
    e = GestureEngine()
    _, t = run(e, one("vsign", "up"), 0, 0.5)
    _, t = run(e, none(), t, 0.6)                     # > grace
    ev, t = run(e, one("vsign", "up"), t, 0.5)        # only 0.5 s of new hold
    assert ev == []


def test_on_ground_up_hands_take_off_before_climb():
    e = GestureEngine()
    ev, t = run(e, one("four", "up"), 0, 1.0, armed=False)
    assert ev == []                                   # climb is blocked; takeoff still needs 2 s
    ev, t = run(e, one("four", "up"), t, 1.3, armed=False)
    assert ev and ev[0].command.action == "arm_takeoff"
    _, t = run(e, none(), t, 0.5, armed=False)
    ev, t = run(e, one("four", "down"), t, 1.0, armed=False)
    assert _vels(ev) == []                            # descend waits until the drone is flying
    ev, _ = run(e, one("four", "up"), t, 1.0, armed=True)
    assert _vels(ev) and _vels(ev)[0].command.vz == -0.5


def test_open_palm_takeoff_and_fist_kill():
    e = GestureEngine()
    ev, _ = run(e, one("open_palm"), 0, 1.5)
    assert ev == []                                   # needs 2 s
    ev, t = run(e, one("open_palm"), 0, 2.2)
    assert ev[0].command.action == "arm_takeoff" and ev[0].command.confirmed
    _, t = run(e, none(), t, 0.5)
    ev, _ = run(e, one("fist"), t, 1.2)
    assert ev[0].gesture == "kill" and ev[0].command is None


def test_dropping_a_steer_is_not_a_kill():
    e = GestureEngine()
    _, t = run(e, one("vsign", "up"), 0, 1.0)
    stop, t = run(e, none(), t, 0.5)
    assert any(x.gesture == "steer_stop" for x in stop)
    ev, t = run(e, one("fist"), t, 1.2)               # lowered hand looks like a fist
    assert not any(x.gesture == "kill" for x in ev)
    _, t = run(e, none(), t, 0.5)
    ev, _ = run(e, one("fist"), t, 1.2)               # a later fist still kills
    assert ev and ev[0].gesture == "kill"


def test_fist_beats_an_open_palm():
    e = GestureEngine()
    ev, _ = run(e, both("open_palm"), 0, 0.2)
    ev, _ = run(e, lambda: [synth_hand("open_palm"), synth_hand("fist", center=(0.7, 0.5))], 0.2, 1.2)
    assert len(ev) == 1 and ev[0].gesture == "kill"


def test_pilot_facing_flips_left_right():
    e = GestureEngine(EngineConfig(pilot_behind_drone=False))
    ev, _ = run(e, one("vsign", "right"), 0, 1.0)
    assert _vels(ev)[0].command.action == "velocity" and _vels(ev)[0].command.vy == -0.25
    e2 = GestureEngine()
    ev, _ = run(e2, one("vsign", "left"), 0, 1.0)
    assert _vels(ev)[0].command.vy == -0.25


def _spin(t, clockwise=True, rev_s=0.9, radius=0.08):
    import math
    ang = (1.0 if clockwise else -1.0) * 2 * math.pi * rev_s * t
    center = (0.5 + radius * math.cos(ang), 0.5 + radius * math.sin(ang))
    return [synth_hand("point", "up", center=center)]


def test_point_up_without_a_circle_climbs_level_1():
    e = GestureEngine()
    ev, _ = run(e, one("point", "up"), 0, 1.5)
    assert _vels(ev) and _vels(ev)[0].gesture == "move_up_1" and _vels(ev)[0].command.vz == -0.125


def test_index_circle_orbits_and_matches_direction_and_speed():
    e = GestureEngine()
    t = 0.0
    events = []
    started = None
    for i in range(40):
        events += e.update(t, _spin(t, clockwise=True, rev_s=0.7))
        if started is None and any(ev.command and ev.command.action == "velocity" for ev in events):
            started = i
        t += 1 / 30
    vels = [ev.command for ev in events if ev.command and ev.command.action == "velocity"]
    assert vels, events
    assert started is not None and started <= 12          # follows within ~0.4 s, no confirmation wait
    assert all(c.vz == 0.0 and c.vy == 0.0 and c.confirmed for c in vels)
    assert vels[-1].yaw_rate > 0 and vels[-1].vx >= 0.5
    assert abs(vels[-1].yaw_rate) >= 60.0

    e2 = GestureEngine()
    t = 0.0
    left = []
    for _ in range(40):
        left += e2.update(t, _spin(t, clockwise=False, rev_s=0.6))
        t += 1 / 30
    left_v = [ev.command for ev in left if ev.command and ev.command.action == "velocity"]
    assert left_v
    assert left_v[-1].yaw_rate < 0 and left_v[-1].vx >= 0.5


def test_stopping_the_finger_circle_holds():
    e = GestureEngine()
    t = 0.0
    for _ in range(12):
        e.update(t, _spin(t, rev_s=0.7))
        t += 1 / 30
    ev, _ = run(e, none(), t, 0.4)
    assert any(x.gesture == "circle_stop" and x.command.action == "hold" for x in ev)


def test_one_finger_circle_finishes_without_more_hand_motion():
    e = GestureEngine()
    t = 0.0
    for _ in range(50):
        e.update(t, _spin(t, rev_s=0.9))
        t += 1 / 30
    assert e.circle.lap
    events = []
    end = t + 7.0
    while t < end:
        events += e.update(t, [])
        t += 1 / 30
    vels = [ev for ev in events if ev.command and ev.command.action == "velocity"]
    assert vels, events
    assert any(ev.gesture == "circle_stop" and ev.note == "circle finished" for ev in events)
    assert not e.circle_busy


def test_circle_survives_a_short_tracking_dropout():
    e = GestureEngine()
    t = 0.0
    for _ in range(20):
        e.update(t, _spin(t))
        t += 1 / 30
    assert e.circle.active
    ev = e.update(t, [])
    assert e.circle.active
    assert not any(x.gesture == "circle_stop" for x in ev)


def test_gesture_commands_pass_the_arbiter():
    """End to end without a vehicle: a held gesture produces a command the arbiter accepts."""
    clock_t = [100.0]
    arb = Arbiter(Limits(), clock=lambda: clock_t[0])
    state = VehicleState(last_heartbeat_t=100.0, mode="GUIDED", armed=True, z=-1.0, flow_quality=200,
                         flow_ok_since=90.0, rangefinder_m=1.0, rangefinder_ok=True, origin_set=True,
                         takeoff_xy=(0.0, 0.0))
    e = GestureEngine()
    ev, _ = run(e, one("vsign", "right"), 0, 1.0)
    cmd = _vels(ev)[0].command.model_copy(update={"confidence": 0.34})
    d = arb.evaluate(cmd, state)
    assert d.accepted, d.reason


# ---------------------------------------------------------------- live/replay helpers (no camera needed)
def test_mediapipe_result_conversion_and_json_roundtrip():
    from types import SimpleNamespace as NS

    from ground.gesture.live import hands_from_json, hands_from_result, hands_to_json
    h = synth_hand("point", "up")
    res = NS(hand_landmarks=[[NS(x=x, y=y, z=z) for x, y, z in h.landmarks]],
             handedness=[[NS(category_name="Left", score=0.9)]])
    hands = hands_from_result(res)
    assert hands[0].handedness == "Left" and classify(hands[0]).name == "steer"
    back = hands_from_json(hands_to_json(hands))
    assert back[0].landmarks == hands[0].landmarks


def test_detected_control_names_the_sign():
    from ground.gesture.live import detected_control
    e = GestureEngine()
    assert detected_control(e) == "no hand"
    e.update(0.0, [synth_hand("open_palm")])
    assert detected_control(e) == "open palm → takeoff"
    e.update(0.1, [synth_hand("vsign", "left")])
    assert "left" in detected_control(e) and "steer" in detected_control(e)


def test_overlay_draws_without_camera():
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    from ground.gesture.live import draw_overlay
    e = GestureEngine()
    hands = [synth_hand("point", "right", scale=2.0)]
    e.update(0.0, hands)
    img = draw_overlay(np.zeros((480, 640, 3), dtype="uint8"), hands, e, 0.1, "status")
    assert img.sum() > 0


def test_demo_script_produces_expected_commands():
    from ground.gesture.replay import demo_frames, run
    log = run(demo_frames(realtime=False))
    gestures = []
    for g, _ in log:
        if not gestures or gestures[-1] != g:
            gestures.append(g)
    assert gestures == ["takeoff", "move_right_2", "steer_stop", "move_left_2", "steer_stop",
                        "move_up_2", "steer_stop", "move_down_2", "steer_stop", "kill"]


def test_camera_helpers(monkeypatch):
    from ground.gesture import camera as cam

    assert cam.resolve_camera("2") == 2
    monkeypatch.setattr(cam, "find_arducam", lambda: "/dev/arducam")
    assert cam.resolve_camera("auto") == "/dev/arducam"
    assert cam.default_rotate("/dev/arducam") == 180
    assert cam.default_rotate("/dev/other") == 0
    monkeypatch.setattr(cam, "find_arducam", lambda: None)
    assert cam.resolve_camera(None) == 0
    assert cam.default_rotate(0) == 0
