"""MCP server tests: a real in-process MCP client calls the drone tools; a fake link stands in."""

import asyncio
import json
import time

import pytest

pytest.importorskip("mcp")

from mcp import Client  # noqa: E402

from ground.arbiter import VehicleState  # noqa: E402
from ground.mcp_server.server import build_server  # noqa: E402
from ground.station import Station  # noqa: E402


class FakeLink:
    def __init__(self, armed=True):
        now = time.monotonic()
        self.state = VehicleState(last_heartbeat_t=now, mode="GUIDED" if armed else "LOITER", armed=armed,
                                  z=-1.0, flow_quality=200, flow_ok_since=now - 5, rangefinder_m=1.0,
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


def call(server, tool, args=None):
    async def go():
        async with Client(server) as c:
            r = await c.call_tool(tool, args or {})
            payload = r.structured_content or json.loads(r.content[0].text)
            return payload.get("result", payload)
    return asyncio.run(go())


def tools(server):
    async def go():
        async with Client(server) as c:
            return [t.name for t in (await c.list_tools()).tools]
    return asyncio.run(go())


@pytest.fixture
def setup(tmp_path):
    link = FakeLink()
    st = Station(link, log_path=tmp_path / "d.jsonl")
    st.takeoff_xy = (0.0, 0.0)
    return link, st, build_server(st)


def test_tool_list(setup):
    _, _, srv = setup
    assert set(tools(srv)) == {"move", "turn", "hold", "land", "request_takeoff", "follow", "go_to_person",
                               "orbit", "stop_following", "status"}


def test_small_move_accepted_and_sent(setup):
    link, _, srv = setup
    out = call(srv, "move", {"right_m": 0.5})
    assert out["accepted"] and ("move_body", (0.0, 0.5, 0.0)) in link.calls


def test_wall_request_refused_with_reason(setup):
    link, _, srv = setup
    out = call(srv, "move", {"forward_m": 5.0})
    assert not out["accepted"] and "step 5.00 m > 1.0 m" in out["reason"]
    assert link.calls == []


def test_up_is_negative_z(setup):
    link, _, srv = setup
    call(srv, "move", {"up_m": 0.3})
    assert ("move_body", (0.0, 0.0, -0.3)) in link.calls


def test_llm_cannot_confirm_takeoff(tmp_path):
    link = FakeLink(armed=False)
    st = Station(link, log_path=tmp_path / "d.jsonl")
    out = call(build_server(st), "request_takeoff")
    assert not out["accepted"] and "confirm" in out["next_step"].lower()
    assert link.calls == []


def test_status(setup):
    _, _, srv = setup
    s = call(srv, "status")
    assert s["armed"] and s["mode"] == "GUIDED" and s["height_m"] == 1.0 and s["position_tracking_ok"]


def test_mcp_has_no_velocity_or_arming_tools(setup):
    _, _, srv = setup
    names = tools(srv)
    assert not {"arm", "disarm", "velocity", "set_param", "mavlink"} & set(names)


def test_orbit_tool(setup):
    link, st, srv = setup
    out = call(srv, "orbit", {"target": "pilot", "direction": "left"})
    assert out["accepted"] and out["reason"] == "orbit: started"
    assert any(r["action"] == "orbit" and r["source"] == "mcp" for r in st.recent)
