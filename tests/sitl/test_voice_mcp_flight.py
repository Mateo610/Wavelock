"""One SITL flight driven by voice transcripts, then by an MCP client (what an LLM agent would call).

    sim/run_sitl.sh &
    WAVELOCK_SITL=tcp:127.0.0.1:5760 pytest -m sitl -s tests/sitl/test_voice_mcp_flight.py
"""

import asyncio
import json
import math
import os
import time

import pytest

from ground.link import MavLink
from ground.station import Station
from ground.voice import VoiceController

URL = os.environ.get("WAVELOCK_SITL")
pytestmark = [pytest.mark.sitl, pytest.mark.skipif(not URL, reason="set WAVELOCK_SITL to run SITL scenarios")]


def say(vc, station, text, wait=2.6):
    res = vc.handle(text)
    outs = [station.submit(c) for c in res.commands]
    print(f'  "{text}" -> tier={res.tier} reply="{res.reply}" '
          + " ".join(("ACCEPTED " if d.accepted else "REFUSED ") + d.reason for d in outs))
    time.sleep(wait)
    return res, outs


def test_voice_then_mcp_flight(tmp_path):
    from mcp import Client

    from ground.mcp_server.server import build_server

    link = MavLink(URL)
    link.connect(timeout=60)
    assert link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    assert link.ensure_origin(60)
    assert link.wait_for(lambda s: s.prearm_ok, 120)
    station = Station(link, log_path=tmp_path / "decisions.jsonl")
    vc = VoiceController()

    # ---- voice
    r, outs = say(vc, station, "take off", 0.5)
    assert outs == [] and "confirm" in r.reply.lower()
    r, outs = say(vc, station, "confirm", 0.5)
    assert outs[0].accepted
    assert link.wait_for(lambda s: s.armed and abs(s.alt - 1.0) < 0.25, 30), f"alt {link.snapshot().alt:.2f}"
    time.sleep(2)
    p0 = link.snapshot()
    _, outs = say(vc, station, "move right one meter", 4)
    assert outs[0].accepted
    p1 = link.snapshot()
    assert 0.8 < math.hypot(p1.x - p0.x, p1.y - p0.y) < 1.2
    _, outs = say(vc, station, "fly forward five meters", 1)
    assert not outs[0].accepted and "step" in outs[0].reason
    _, outs = say(vc, station, "turn left 90 degrees", 4)
    assert outs[0].accepted

    # ---- MCP (an LLM agent's view of the drone)
    server = build_server(station)

    async def agent():
        results = {}
        async with Client(server) as c:
            async def call(name, args=None):
                r = await c.call_tool(name, args or {})
                payload = r.structured_content or json.loads(r.content[0].text)
                payload = payload.get("result", payload)
                print(f"  mcp {name}({args or ''}) -> {payload}")
                return payload
            results["status"] = await call("status")
            results["wall"] = await call("move", {"forward_m": 5.0})
            await asyncio.sleep(0.6)
            results["back"] = await call("move", {"forward_m": -0.5})
            await asyncio.sleep(3.5)
            results["land"] = await call("land")
        return results

    res = asyncio.run(agent())
    assert res["status"]["armed"] and res["status"]["mode"] == "GUIDED"
    assert not res["wall"]["accepted"] and "step 5.00 m > 1.0 m" in res["wall"]["reason"]
    assert res["back"]["accepted"] and res["land"]["accepted"]
    assert link.wait_for(lambda s: not s.armed, 45), "did not land"
    link.close()
