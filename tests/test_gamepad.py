"""Gamepad: stick math, soft box, and the button/manual-mode state machine (no pygame needed)."""

import time

import pytest

from ground.arbiter import Command, VehicleState
from ground.gamepad import Frame, GamepadController, StickTuning, shape, soft_box, sticks_to_pwm
from ground.station import Station

# ------------------------------------------------------------------ stick math


def test_shape_deadzone_and_ends():
    assert shape(0.05, 0.08, 0.3) == 0.0
    assert shape(1.0, 0.08, 0.3) == pytest.approx(1.0)
    assert shape(-1.0, 0.08, 0.3) == pytest.approx(-1.0)
    assert shape(1.7, 0.08, 0.3) == pytest.approx(1.0)          # clamps junk input


def test_shape_expo_is_gentle_near_centre_and_monotonic():
    lin, ex = shape(0.5, 0.0, 0.0), shape(0.5, 0.0, 0.3)
    assert ex < lin
    vals = [shape(v / 20, 0.08, 0.3) for v in range(-20, 21)]
    assert vals == sorted(vals)


def test_centred_sticks_are_neutral():
    assert sticks_to_pwm(0, 0, 0, 0) == (1500, 1500, 1500, 1500)


def test_mode2_directions_match_ardupilot():
    roll, pitch, thr, yaw = sticks_to_pwm(lx=0, ly=0, rx=0, ry=-1)   # right stick UP
    assert pitch < 1500                                              # ArduPilot: low pitch PWM = forward
    roll, *_ = sticks_to_pwm(0, 0, 1, 0)
    assert roll > 1500                                               # right
    _, _, thr, _ = sticks_to_pwm(0, -1, 0, 0)                        # left stick UP
    assert thr > 1500                                                # climb
    *_, yaw = sticks_to_pwm(1, 0, 0, 0)
    assert yaw > 1500                                                # yaw right


def test_authority_is_scaled_for_indoors():
    t = StickTuning()
    roll, pitch, thr, yaw = sticks_to_pwm(1, -1, 1, 1, t)
    assert roll == 1500 + 500 * t.roll_pitch
    assert thr == 1500 + 500 * t.throttle
    assert yaw == 1500 + 500 * t.yaw


def test_soft_box_inside_passes_through():
    assert soft_box(1700, 1300, (0.5, 0.5), (0, 0), 0, 2.0) == (1700, 1300)


def test_soft_box_blocks_outward_only():
    # past the north edge, facing north: forward (low pitch) is blocked, backward allowed
    assert soft_box(1500, 1300, (2.3, 0), (0, 0), 0, 2.0) == (1500, 1500)
    assert soft_box(1500, 1700, (2.3, 0), (0, 0), 0, 2.0) == (1500, 1700)


def test_soft_box_respects_heading():
    # facing east (yaw 90), past the north edge: stick LEFT points north -> blocked; RIGHT (south) is fine
    roll, pitch = soft_box(1300, 1500, (2.3, 0), (0, 0), 90, 2.0)
    assert (roll, pitch) == (1500, 1500)
    assert soft_box(1700, 1500, (2.3, 0), (0, 0), 90, 2.0) == (1700, 1500)

# ------------------------------------------------------------------ state machine


class FakeLink:
    def __init__(self, **kw):
        now = time.monotonic()
        base = dict(last_heartbeat_t=now, mode="GUIDED", armed=True, z=-1.0, flow_quality=200,
                    flow_ok_since=now - 5, rangefinder_m=1.0, rangefinder_ok=True, origin_set=True)
        base.update(kw)
        self.state = VehicleState(**base)
        self.calls = []
        self.statustext = []

    def snapshot(self):
        self.state.last_heartbeat_t = time.monotonic()
        return self.state.model_copy()

    def set_mode(self, mode):
        self.calls.append(("set_mode", (mode,)))
        self.state.mode = mode

    def disarm(self, force=False):
        self.calls.append(("disarm", (force,)))
        self.state.armed = False

    def hold(self):
        self.calls.append(("hold", ()))
        self.state.mode = "GUIDED"

    def land(self):
        self.calls.append(("land", ()))
        self.state.mode = "LAND"

    def __getattr__(self, name):
        def rec(*a, **k):
            self.calls.append((name, a))
            if name == "takeoff_assisted":
                self.state.armed = True
                return True, "airborne in GUIDED"
        return rec

    def called(self, name):
        return [c for c in self.calls if c[0] == name]


def make(tmp_path, **kw):
    link = FakeLink(**kw)
    station = Station(link, log_path=tmp_path / "d.jsonl")
    pending = []
    gc = GamepadController(station, runner=pending.append)
    return gc, station, link, pending


def press(gc, t, *buttons, **sticks):
    gc.update(Frame(t=t, buttons=frozenset(buttons), **sticks))


def test_kill_needs_both_shoulders_and_fires_once(tmp_path):
    gc, st, link, _ = make(tmp_path)
    press(gc, 0.0, "leftshoulder")
    assert not link.called("disarm")
    press(gc, 0.1, "leftshoulder", "rightshoulder")
    press(gc, 0.2, "leftshoulder", "rightshoulder")          # still held: no repeat
    assert link.called("disarm") == [("disarm", (True,))]   # force disarm
    assert not link.state.armed


def test_takeoff_needs_a_1_5_s_hold_and_only_when_disarmed(tmp_path):
    gc, st, link, pending = make(tmp_path, armed=False, mode="LOITER", z=0.0, rangefinder_m=0.1)
    press(gc, 0.0, "a")
    press(gc, 1.0, "a")
    assert not pending
    press(gc, 1.6, "a")
    press(gc, 2.0, "a")
    assert len(pending) == 1                                 # once per hold
    pending[0]()                                             # run the background job
    assert link.called("takeoff_assisted")
    press(gc, 2.1)                                           # release
    press(gc, 2.2, "a")
    press(gc, 4.0, "a")
    assert len(pending) == 1                                 # armed now: no second takeoff


def test_land_and_hold_buttons(tmp_path):
    gc, st, link, _ = make(tmp_path)
    press(gc, 0.0, "x")
    assert link.called("hold")
    press(gc, 0.1)
    press(gc, 0.2, "b")
    assert link.called("land")


def test_triangle_toggles_manual_loiter_and_streams_sticks(tmp_path):
    gc, st, link, _ = make(tmp_path)
    press(gc, 0.0, "y")
    assert st.manual_active and link.state.mode == "LOITER"
    assert link.called("neutral_sticks")                    # centred before the mode switch
    press(gc, 0.1, ry=-1.0)                                  # right stick up = forward
    roll, pitch, thr, yaw = link.called("rc_sticks")[-1][1]
    assert pitch < 1500 and roll == thr == yaw == 1500
    press(gc, 0.2)
    press(gc, 0.3, "y")                                      # toggle off -> GUIDED hold
    assert not st.manual_active and link.state.mode == "GUIDED"


def test_sticks_do_nothing_outside_manual(tmp_path):
    gc, st, link, _ = make(tmp_path)
    press(gc, 0.0, rx=1.0, ry=-1.0)
    assert not link.called("rc_sticks")


def test_disconnect_in_manual_brakes(tmp_path):
    gc, st, link, _ = make(tmp_path)
    press(gc, 0.0, "y")
    gc.update(Frame(t=0.1, connected=False))
    assert not st.manual_active and link.called("hold")


def test_drone_leaving_loiter_ends_manual(tmp_path):
    gc, st, link, _ = make(tmp_path)
    press(gc, 0.0, "y")
    link.state.mode = "LAND"                                 # e.g. GCS failsafe or a voice "land"
    press(gc, 0.1, rx=1.0)
    assert not st.manual_active
    assert not any(c[1][0] > 1500 for c in link.called("rc_sticks"))


def test_manual_refused_when_not_flying(tmp_path):
    gc, st, link, _ = make(tmp_path, armed=False, mode="LOITER", z=0.0)
    press(gc, 0.0, "y")
    assert not st.manual_active
    assert "REFUSED" in gc.events[-1]


def test_manual_refused_on_bad_flow(tmp_path):
    gc, st, link, _ = make(tmp_path, flow_quality=10)
    press(gc, 0.0, "y")
    assert not st.manual_active


def test_manual_locks_out_voice_and_gestures(tmp_path):
    gc, st, link, _ = make(tmp_path)
    press(gc, 0.0, "y")
    press(gc, 0.1)
    d = st.submit(Command(source="voice", action="move", dx=1.0))
    assert not d.accepted
    d = st.submit(Command(source="voice", action="land"))    # but safe actions always get through
    assert d.accepted and not st.manual_active


def test_buttons_ignored_during_takeoff_except_land_and_kill(tmp_path):
    gc, st, link, pending = make(tmp_path, armed=False, mode="LOITER", z=0.0, rangefinder_m=0.1)
    press(gc, 0.0, "a")
    press(gc, 1.6, "a")                                      # takeoff job queued, not finished
    press(gc, 1.7, "x")
    press(gc, 1.75, "y")
    assert not link.called("hold") and not link.called("set_mode") and not st.manual_active
    press(gc, 1.8, "leftshoulder", "rightshoulder")
    assert link.called("disarm")


def test_kill_is_logged(tmp_path):
    gc, st, link, _ = make(tmp_path)
    press(gc, 0.0, "leftshoulder", "rightshoulder")
    assert '"action": "kill"' in (tmp_path / "d.jsonl").read_text()
