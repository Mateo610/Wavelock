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


@pytest.mark.parametrize("pose", ["point", "thumb", "vsign"])
@pytest.mark.parametrize("direction", DIRS)
def test_directional_poses(pose, direction):
    p = classify(synth_hand(pose, direction))
    assert (p.name, p.direction) == (pose, direction) and p.confidence > 0.9


def test_scale_and_position_invariant():
    for scale in (0.5, 1.0, 2.0):
        for center in ((0.2, 0.3), (0.8, 0.7)):
            p = classify(synth_hand("point", "left", center=center, scale=scale))
            assert (p.name, p.direction) == ("point", "left")


def test_noise_misses_are_safe():
    """Under landmark noise the classifier may miss (-> 'none'), but must not report a DIFFERENT gesture."""
    rng = random.Random(7)
    wrong = total = correct = 0
    for pose in ("point", "thumb", "vsign"):
        for d in DIRS:
            for _ in range(60):
                h = synth_hand(pose, d, noise=0.005, scale=rng.uniform(0.6, 1.6), rng=rng,
                               center=(rng.uniform(0.3, 0.7), rng.uniform(0.3, 0.7)))
                p = classify(h)
                total += 1
                if (p.name, p.direction) == (pose, d):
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


def run(engine, hands_fn, start, secs):
    """Feed `secs` of frames at 30 fps; returns (events, end_time)."""
    events, t = [], start
    for _ in range(int(secs * FPS)):
        events += engine.update(t, hands_fn())
        t += 1 / FPS
    return events, t


def both(pose, d=None):
    return lambda: [synth_hand(pose, d, center=(0.3, 0.5)),
                    synth_hand(pose, d, center=(0.7, 0.5), handedness="Left")]


def one(pose, d=None):
    return lambda: [synth_hand(pose, d)]


def none():
    return lambda: []


def enter_mode(e, t=0.0):
    ev, t = run(e, both("open_palm"), t, 1.7)
    assert [x.gesture for x in ev] == ["enter_command_mode"]
    ev2, t = run(e, none(), t, 0.4)
    return t


# ---------------------------------------------------------------- engine
def test_command_mode_required_for_moves():
    e = GestureEngine()
    ev, _ = run(e, one("point", "right"), 0, 1.2)
    assert len(ev) == 1 and ev[0].command is None and "command mode" in ev[0].note


def test_move_after_command_mode():
    e = GestureEngine()
    t = enter_mode(e)
    ev, _ = run(e, one("point", "right"), t, 1.0)
    assert len(ev) == 1
    c = ev[0].command
    assert c.action == "move" and c.dy == 0.5 and c.source == "gesture"


def test_hold_time_required():
    e = GestureEngine()
    t = enter_mode(e)
    ev, _ = run(e, one("point", "right"), t, 0.5)     # < 0.8 s
    assert ev == []


def test_latch_no_repeat_until_released():
    e = GestureEngine()
    t = enter_mode(e)
    ev, t = run(e, one("point", "up"), t, 3.0)        # held 3 s -> fires once
    assert len(ev) == 1 and ev[0].command.dz == -0.3
    _, t = run(e, none(), t, 0.5)                     # release
    ev, _ = run(e, one("point", "up"), t, 1.0)
    assert len(ev) == 1                               # fires again after release


def test_short_dropout_does_not_reset_hold():
    e = GestureEngine()
    t = enter_mode(e)
    ev1, t = run(e, one("vsign", "up"), t, 0.5)
    ev2, t = run(e, none(), t, 0.15)                  # tracking blip < grace
    ev3, t = run(e, one("vsign", "up"), t, 0.4)
    fired = [x for x in ev1 + ev2 + ev3 if x.command]
    assert len(fired) == 1 and fired[0].command.dx == 0.5


def test_long_dropout_resets_hold():
    e = GestureEngine()
    t = enter_mode(e)
    _, t = run(e, one("vsign", "up"), t, 0.5)
    _, t = run(e, none(), t, 0.5)                     # > grace
    ev, t = run(e, one("vsign", "up"), t, 0.5)        # only 0.5 s of new hold
    assert ev == []


def test_land_and_hold_work_without_command_mode():
    e = GestureEngine()
    ev, t = run(e, one("fist"), 0, 1.2)
    assert ev[0].command.action == "land"
    _, t = run(e, none(), t, 0.5)
    ev, _ = run(e, one("open_palm"), t, 0.8)
    assert ev[0].command.action == "hold"


def test_takeoff_is_confirmed_two_hand_hold():
    e = GestureEngine()
    t = enter_mode(e)
    ev, _ = run(e, both("thumb", "up"), t, 1.5)
    assert ev == []                                   # needs 2 s
    ev, _ = run(e, both("thumb", "up"), t + 1.5, 1.0)
    cmds = [x.command for x in ev if x.command]
    assert cmds and cmds[0].action == "arm_takeoff" and cmds[0].confirmed


def test_command_mode_times_out():
    e = GestureEngine(EngineConfig(command_mode_s=2.0))
    t = enter_mode(e)
    _, t = run(e, none(), t, 2.5)
    ev, _ = run(e, one("point", "left"), t, 1.0)
    assert ev[0].command is None


def test_yaw_and_pilot_facing_flip():
    e = GestureEngine(EngineConfig(pilot_behind_drone=False))
    t = enter_mode(e)
    ev, _ = run(e, one("thumb", "right"), t, 1.0)
    assert ev[0].command.action == "yaw" and ev[0].command.yaw_deg == -45.0   # mirrored when facing the pilot
    e2 = GestureEngine()
    t = enter_mode(e2)
    ev, _ = run(e2, one("point", "left"), t, 1.0)
    assert ev[0].command.dy == -0.5


def test_gesture_commands_pass_the_arbiter():
    """End to end without a vehicle: a held gesture produces a command the arbiter accepts."""
    clock_t = [100.0]
    arb = Arbiter(Limits(), clock=lambda: clock_t[0])
    state = VehicleState(last_heartbeat_t=100.0, mode="GUIDED", armed=True, z=-1.0, flow_quality=200,
                         flow_ok_since=90.0, rangefinder_m=1.0, rangefinder_ok=True, origin_set=True,
                         takeoff_xy=(0.0, 0.0))
    e = GestureEngine()
    t = enter_mode(e)
    ev, _ = run(e, one("point", "right"), t, 1.0)
    d = arb.evaluate(ev[0].command, state)
    assert d.accepted, d.reason


# ---------------------------------------------------------------- live/replay helpers (no camera needed)
def test_mediapipe_result_conversion_and_json_roundtrip():
    from types import SimpleNamespace as NS

    from ground.gesture.live import hands_from_json, hands_from_result, hands_to_json
    h = synth_hand("point", "up")
    res = NS(hand_landmarks=[[NS(x=x, y=y, z=z) for x, y, z in h.landmarks]],
             handedness=[[NS(category_name="Left", score=0.9)]])
    hands = hands_from_result(res)
    assert hands[0].handedness == "Left" and classify(hands[0]).name == "point"
    back = hands_from_json(hands_to_json(hands))
    assert back[0].landmarks == hands[0].landmarks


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
    gestures = [g for g, _ in log]
    assert gestures == ["enter_command_mode", "takeoff", "move_right", "move_forward", "yaw_right",
                        "move_up", "land"]
