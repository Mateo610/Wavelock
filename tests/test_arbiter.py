"""Every rejection reason, clamp and bypass in the arbiter has a test here."""

import pytest

from ground.arbiter import Arbiter, Command, Limits, VehicleState


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


@pytest.fixture
def clock():
    return Clock()


@pytest.fixture
def arb(clock):
    return Arbiter(Limits(), clock=clock)


def flying(clock, **kw):
    """Healthy, armed, GUIDED, hovering at 1 m in the middle of the box."""
    base = dict(last_heartbeat_t=clock.t, mode="GUIDED", armed=True, x=0, y=0, z=-1.0,
                flow_quality=200, flow_ok_since=clock.t - 5, rangefinder_m=1.0, rangefinder_ok=True,
                origin_set=True, takeoff_xy=(0.0, 0.0))
    base.update(kw)
    return VehicleState(**base)


def grounded(clock, **kw):
    s = flying(clock, armed=False, mode="LOITER", z=0.0, rangefinder_m=0.1, takeoff_xy=None)
    return s.model_copy(update=kw)


def mv(source="voice", **kw):
    return Command(source=source, action="move", **kw)


# ---------------------------------------------------------------- happy paths
def test_move_ok(arb, clock):
    d = arb.evaluate(mv(dx=0.5), flying(clock))
    assert d.accepted and d.sent == {"type": "move_body", "dx": 0.5, "dy": 0.0, "dz": 0.0}


def test_takeoff_ok_with_confirmation(arb, clock):
    d = arb.evaluate(Command(source="gesture", action="arm_takeoff", confirmed=True), grounded(clock))
    assert d.accepted and d.sent == {"type": "arm_takeoff", "alt": 1.0, "handover_alt": 0.5}


# ---------------------------------------------------------------- 0. abort
def test_abort_bypasses_dead_link(arb, clock):
    d = arb.evaluate(Command(source="abort", action="abort"), flying(clock, last_heartbeat_t=0))
    assert d.accepted and d.sent == {"type": "land"}


# ---------------------------------------------------------------- 1. link
def test_reject_stale_heartbeat(arb, clock):
    d = arb.evaluate(mv(dx=0.5), flying(clock, last_heartbeat_t=clock.t - 2))
    assert not d.accepted and d.reason.startswith("link")


# ---------------------------------------------------------------- 2. whitelist
@pytest.mark.parametrize("source,action", [("follow", "move"), ("gesture", "orbit"),
                                           ("mcp", "velocity"), ("gesture", "goto_person")])
def test_whitelist(arb, clock, source, action):
    d = arb.evaluate(Command(source=source, action=action, dx=0.5), flying(clock))
    assert not d.accepted and d.reason.startswith("whitelist")


# ---------------------------------------------------------------- safe actions
def test_land_allowed_even_with_bad_flow_and_lock(arb, clock):
    arb.evaluate(Command(source="pilot_ui", action="hold"), flying(clock))        # pilot takes lock
    d = arb.evaluate(Command(source="gesture", action="land"),
                     flying(clock, flow_quality=0, rangefinder_ok=False))
    assert d.accepted and d.sent == {"type": "land"}


def test_land_rejected_when_disarmed(arb, clock):
    d = arb.evaluate(Command(source="voice", action="land"), grounded(clock))
    assert not d.accepted and "disarmed" in d.reason


def test_hold_ok(arb, clock):
    assert arb.evaluate(Command(source="follow", action="hold"), flying(clock)).sent == {"type": "hold"}


# ---------------------------------------------------------------- 3. mode
def test_takeoff_needs_confirmation(arb, clock):
    d = arb.evaluate(Command(source="voice", action="arm_takeoff"), grounded(clock))
    assert not d.accepted and d.reason.startswith("confirm")


def test_takeoff_rejected_if_armed(arb, clock):
    d = arb.evaluate(Command(source="voice", action="arm_takeoff", confirmed=True), flying(clock))
    assert not d.accepted and "already armed" in d.reason


def test_takeoff_allowed_with_rangefinder_reading_zero_on_ground(arb, clock):
    """Real SITL behavior: on the floor the rangefinder reads 0 m (out of range) and flow quality is low."""
    s = grounded(clock, rangefinder_m=0.0, rangefinder_ok=False, flow_quality=51, flow_ok_since=None)
    assert arb.evaluate(Command(source="voice", action="arm_takeoff", confirmed=True), s).accepted


def test_takeoff_needs_rangefinder_data(arb, clock):
    d = arb.evaluate(Command(source="voice", action="arm_takeoff", confirmed=True),
                     grounded(clock, rangefinder_m=None))
    assert not d.accepted and "rangefinder" in d.reason


def test_takeoff_blocked_when_prearm_failing(arb, clock):
    d = arb.evaluate(Command(source="voice", action="arm_takeoff", confirmed=True),
                     grounded(clock, prearm_ok=False))
    assert not d.accepted and "pre-arm" in d.reason


def test_takeoff_needs_origin(arb, clock):
    d = arb.evaluate(Command(source="voice", action="arm_takeoff", confirmed=True),
                     grounded(clock, origin_set=False))
    assert not d.accepted and "origin" in d.reason


def test_move_needs_guided(arb, clock):
    d = arb.evaluate(mv(dx=0.5), flying(clock, mode="LOITER"))
    assert not d.accepted and "GUIDED" in d.reason


def test_move_needs_armed(arb, clock):
    d = arb.evaluate(mv(dx=0.5), flying(clock, armed=False))
    assert not d.accepted and "not armed" in d.reason


# ---------------------------------------------------------------- 4. priority
def test_lower_priority_blocked_after_voice(arb, clock):
    assert arb.evaluate(mv("voice", dx=0.5), flying(clock)).accepted
    clock.t += 0.6
    d = arb.evaluate(mv("gesture", dx=0.5), flying(clock))
    assert not d.accepted and d.reason.startswith("priority")
    clock.t += 2.0                                        # lock expires
    assert arb.evaluate(mv("gesture", dx=0.5), flying(clock)).accepted


# ---------------------------------------------------------------- 5. flow gate
@pytest.mark.parametrize("kw,frag", [({"rangefinder_ok": False}, "rangefinder"),
                                     ({"flow_quality": 10}, "quality"),
                                     ({"flow_ok_since": None}, "not stable")])
def test_flow_gate(arb, clock, kw, frag):
    d = arb.evaluate(mv(dx=0.5), flying(clock, **kw))
    assert not d.accepted and d.reason.startswith("flow gate") and frag in d.reason


def test_flow_gate_recently_recovered(arb, clock):
    d = arb.evaluate(mv(dx=0.5), flying(clock, flow_ok_since=clock.t - 0.2))
    assert not d.accepted and "not stable" in d.reason


# ---------------------------------------------------------------- 6. confidence
def test_low_confidence_gesture(arb, clock):
    d = arb.evaluate(mv("gesture", dx=0.5, confidence=0.5), flying(clock))
    assert not d.accepted and d.reason.startswith("confidence")


def test_low_confidence_but_confirmed(arb, clock):
    assert arb.evaluate(mv("gesture", dx=0.5, confidence=0.5, confirmed=True), flying(clock)).accepted


# ---------------------------------------------------------------- 7. rate
def test_discrete_rate_limit(arb, clock):
    assert arb.evaluate(mv(dx=0.5), flying(clock)).accepted
    clock.t += 0.1
    d = arb.evaluate(mv(dx=0.5), flying(clock, x=0.5))
    assert not d.accepted and d.reason.startswith("rate")


def test_velocity_rate_limit(arb, clock):
    v = Command(source="follow", action="velocity", vx=0.2)
    assert arb.evaluate(v, flying(clock)).accepted
    clock.t += 0.01
    d = arb.evaluate(v, flying(clock))
    assert not d.accepted and "velocity stream" in d.reason


# ---------------------------------------------------------------- 8. bounds / box
def test_step_too_big(arb, clock):
    d = arb.evaluate(mv(dx=1.5), flying(clock))
    assert not d.accepted and "step" in d.reason


def test_zero_move(arb, clock):
    assert not arb.evaluate(mv(), flying(clock)).accepted


def test_altitude_ceiling(arb, clock):
    d = arb.evaluate(mv(dz=-1.0), flying(clock, rangefinder_m=1.5))          # up 1 m from 1.5 m
    assert not d.accepted and "altitude" in d.reason


def test_altitude_floor(arb, clock):
    d = arb.evaluate(mv(dz=0.8), flying(clock))                              # down to 0.2 m
    assert not d.accepted and "altitude" in d.reason


def test_box_clamps_wall_move(arb, clock):
    d = arb.evaluate(mv(dx=1.0), flying(clock, x=1.5))                       # would end at 2.5 m
    assert d.accepted and d.clamped and d.sent["dx"] == pytest.approx(0.5)


def test_box_uses_yaw(arb, clock):
    # facing east (yaw 90): "forward" moves +E
    d = arb.evaluate(mv(dx=1.0), flying(clock, y=1.5, yaw_deg=90))
    assert d.accepted and d.clamped and d.sent["dx"] == pytest.approx(0.5)


def test_box_rejects_move_already_on_the_edge(arb, clock):
    d = arb.evaluate(mv(dx=0.5), flying(clock, x=2.0))
    assert not d.accepted and d.reason.startswith("box")


def test_yaw_ok_and_limits(arb, clock):
    assert arb.evaluate(Command(source="voice", action="yaw", yaw_deg=90), flying(clock)).accepted
    clock.t += 1
    d = arb.evaluate(Command(source="voice", action="yaw", yaw_deg=270), flying(clock))
    assert not d.accepted


def test_velocity_clamped(arb, clock):
    d = arb.evaluate(Command(source="follow", action="velocity", vx=2.0, yaw_rate=200), flying(clock))
    assert d.accepted and d.clamped
    assert d.sent["vx"] == pytest.approx(0.5) and d.sent["yaw_rate"] == 60


def test_velocity_zeroed_at_box_edge(arb, clock):
    d = arb.evaluate(Command(source="follow", action="velocity", vx=0.5), flying(clock, x=1.95))
    assert d.accepted and d.clamped and d.sent["vx"] == 0.0


def test_velocity_vertical_blocked_at_ceiling(arb, clock):
    d = arb.evaluate(Command(source="follow", action="velocity", vz=-0.5),
                     flying(clock, rangefinder_m=1.95))
    assert d.accepted and d.sent["vz"] == 0.0


def test_goto_needs_target(arb, clock):
    d = arb.evaluate(Command(source="voice", action="goto_person"), flying(clock))
    assert not d.accepted
    clock.t += 1
    d = arb.evaluate(Command(source="voice", action="goto_person", target="Andy"), flying(clock))
    assert d.accepted and d.sent["target"] == "Andy"


def test_mcp_wall_request_refused(arb, clock):
    """The demo shot: an LLM asks for a 5 m dash into the wall."""
    d = arb.evaluate(Command(source="mcp", action="move", dx=5.0), flying(clock))
    assert not d.accepted and "step" in d.reason


def test_follow_request_hands_the_lock_to_the_behaviour():
    from ground.arbiter import Arbiter, Command

    t = [100.0]
    arb = Arbiter(clock=lambda: t[0])
    s = healthy_state_for_lock_test(t[0])
    assert arb.evaluate(Command(source="voice", action="follow"), s).accepted
    t[0] += 0.1
    d = arb.evaluate(Command(source="follow", action="velocity", vx=0.2, confidence=0.9), s)
    assert d.accepted, d.reason
    t[0] += 0.6
    assert arb.evaluate(Command(source="voice", action="move", dx=0.5), s).accepted   # voice still preempts
    t[0] += 0.1
    d = arb.evaluate(Command(source="follow", action="velocity", vx=0.2, confidence=0.9), s)
    assert not d.accepted and "priority" in d.reason


def healthy_state_for_lock_test(now):
    from ground.arbiter import VehicleState

    return VehicleState(last_heartbeat_t=now, mode="GUIDED", armed=True, z=-1.0, flow_quality=200,
                        flow_ok_since=now - 5, rangefinder_m=1.0, rangefinder_ok=True, origin_set=True,
                        takeoff_xy=(0.0, 0.0))
