"""Station wiring: accepted commands reach the link, rejected ones don't, everything is logged."""

import json
import time

from ground.arbiter import Command, VehicleState
from ground.station import Station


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

    def wait_for(self, pred, timeout, poll=0.1):
        return pred(self.state)

    def __getattr__(self, name):
        def rec(*a, **k):
            self.calls.append((name, a))
            if name == "takeoff_assisted":
                self.state.armed = True
                return True, "airborne in GUIDED"
        return rec


def test_accepted_move_reaches_link(tmp_path):
    link = FakeLink()
    st = Station(link, log_path=tmp_path / "d.jsonl")
    st.takeoff_xy = (0.0, 0.0)
    d = st.submit(Command(source="voice", action="move", dx=0.5))
    assert d.accepted and ("move_body", (0.5, 0.0, 0.0)) in link.calls


def test_rejected_command_not_sent_and_logged(tmp_path):
    link = FakeLink()
    log = tmp_path / "d.jsonl"
    st = Station(link, log_path=log)
    st.takeoff_xy = (0.0, 0.0)
    d = st.submit(Command(source="mcp", action="move", dx=5.0))
    assert not d.accepted and link.calls == []
    rec = json.loads(log.read_text().strip().splitlines()[-1])
    assert rec["accepted"] is False and "step" in rec["reason"]


def test_takeoff_sequence_sets_box_center(tmp_path):
    link = FakeLink()
    link.state.armed = False
    link.state.x, link.state.y = 0.3, -0.2
    st = Station(link, log_path=tmp_path / "d.jsonl")
    d = st.submit(Command(source="pilot_ui", action="arm_takeoff", confirmed=True))
    assert d.accepted
    assert [c[0] for c in link.calls] == ["takeoff_assisted"]
    assert st.takeoff_xy == (0.3, -0.2) and st.last_execution[0]


def test_pilot_takeoff_mode_does_not_touch_link(tmp_path):
    link = FakeLink()
    link.state.armed = False
    st = Station(link, log_path=tmp_path / "d.jsonl", assisted_takeoff=False)
    d = st.submit(Command(source="pilot_ui", action="arm_takeoff", confirmed=True))
    assert d.accepted and link.calls == [] and "pilot" in st.last_execution[1]
