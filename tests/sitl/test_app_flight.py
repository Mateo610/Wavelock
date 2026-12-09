"""The single ground app flying SITL end to end THROUGH THE DASHBOARD API: the same HTTP calls the laptop
page makes, one shared Station, a virtual camera for follow.

    sim/run_sitl.sh &
    WAVELOCK_SITL=tcp:127.0.0.1:5760 pytest -m sitl -s tests/sitl/test_app_flight.py
"""

import json
import math
import os
import threading
import time
import urllib.request

import pytest

from ground.app import App
from ground.app.web import DashboardServer
from ground.follow import BehaviorRunner
from ground.follow.virtual import VirtualCamera, VirtualPerson
from ground.link import MavLink
from ground.station import Station
from ground.voice.service import VoiceService

URL = os.environ.get("WAVELOCK_SITL")
pytestmark = [pytest.mark.sitl, pytest.mark.skipif(not URL, reason="set WAVELOCK_SITL to run SITL scenarios")]
TOKEN = "sitl-test-token-0123456789"


@pytest.fixture(scope="module")
def rig(tmp_path_factory):
    link = MavLink(URL)
    link.connect(timeout=60)
    assert link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    assert link.ensure_origin(60)
    log = os.environ.get("WAVELOCK_KEEP_LOG")              # keep the session log (e.g. for the report)
    st = Station(link, log_path=log or tmp_path_factory.mktemp("logs") / "d.jsonl")
    cam = VirtualCamera(link, [])
    st.behaviors = BehaviorRunner(st, cam)
    app = App(st, perception=None, voice=VoiceService(st))
    app.start_telemetry_log()
    srv = DashboardServer(app, "127.0.0.1", 0, TOKEN)
    threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    yield app, link, cam, base
    srv.shutdown()
    app.close()
    link.close()


def api(base, path, body=None):
    h = {"X-Wavelock-Token": TOKEN}
    data = None
    if body is not None:
        data = json.dumps(body).encode()
        h.update({"Content-Type": "application/json", "X-Wavelock": "1"})
    r = urllib.request.Request(base + path, data=data, headers=h, method="POST" if data else "GET")
    with urllib.request.urlopen(r, timeout=10) as resp:
        return json.loads(resp.read())


def wait_state(base, pred, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        s = api(base, "/api/state")
        if pred(s):
            return s
        time.sleep(0.2)
    raise AssertionError(f"timed out; last state: {json.dumps(s)[:600]}")


def takeoff(base, link):
    assert link.wait_for(lambda s: s.prearm_ok, 120), link.statustext[-3:]
    assert api(base, "/api/command", {"action": "arm_takeoff", "confirmed": True})["accepted"]
    wait_state(base, lambda s: s["link"]["mode"] == "GUIDED" and abs(s["link"]["alt_m"] - 1.0) < 0.15
               and not s["station"]["taking_off"], 40)
    time.sleep(1.5)


def test_land_during_takeoff_cancels_it(rig):
    app, link, cam, base = rig
    assert link.wait_for(lambda s: s.prearm_ok, 120), link.statustext[-3:]
    assert api(base, "/api/command", {"action": "arm_takeoff", "confirmed": True})["accepted"]
    wait_state(base, lambda s: s["link"]["armed"] and s["link"]["alt_m"] > 0.2, 20)     # climbing, ALT_HOLD
    d = api(base, "/api/command", {"action": "land"})
    assert d["accepted"], d
    modes = set()
    end = time.monotonic() + 40
    while time.monotonic() < end and link.snapshot().armed:
        modes.add(link.snapshot().mode)
        time.sleep(0.1)
    print(f"\nmodes after land: {modes}; last: {app.station.last_execution}")
    assert not link.snapshot().armed
    assert "GUIDED" not in modes, "the cancelled takeoff still switched to GUIDED"
    assert app.station.last_execution == (False, "takeoff cancelled")
    time.sleep(3)


def test_fly_from_the_dashboard(rig):
    app, link, cam, base = rig
    takeoff(base, link)

    # nudge forward 0.5 m (the ▲ button)
    s0 = link.snapshot()
    assert api(base, "/api/command", {"action": "move", "dx": 0.5})["accepted"]
    time.sleep(4)
    s1 = link.snapshot()
    moved = math.hypot(s1.x - s0.x, s1.y - s0.y)
    print(f"\nnudge: moved {moved:.2f} m")
    assert 0.35 < moved < 0.65

    # typed voice command
    r = api(base, "/api/say", {"text": "turn right 90 degrees"})
    assert r["results"] and r["results"][0]["accepted"], r
    time.sleep(5)
    turned = (link.snapshot().yaw_deg - s1.yaw_deg + 540) % 360 - 180
    print(f"voice turn: {turned:.0f} deg")
    assert 75 < turned < 105

    # follow a virtual person in front, from the Follow button
    s = link.snapshot()
    yaw = math.radians(s.yaw_deg)
    spot = (s.x + 3.0 * math.cos(yaw), s.y + 3.0 * math.sin(yaw))
    cam.people = [VirtualPerson("andy", lambda t: spot)]
    assert api(base, "/api/command", {"action": "follow"})["accepted"]
    st = wait_state(base, lambda s: s["behavior"]["state"] == "following", 6)
    st = wait_state(base, lambda s: s["behavior"]["distance_m"] is not None
                    and abs(s["behavior"]["distance_m"] - 2.0) < 0.3, 15)
    print(f"follow: {st['behavior']['state']} at {st['behavior']['distance_m']} m")

    # a refused request shows up in the decision list with its reason
    r = api(base, "/api/say", {"text": "go up 3 meters"})
    assert not r["results"][0]["accepted"]
    s = api(base, "/api/state")
    assert any(not d["accepted"] for d in s["recent"])

    # land stops the follow loop and lands
    assert api(base, "/api/command", {"action": "land"})["accepted"]
    wait_state(base, lambda s: not s["link"]["armed"], 40)
    s = api(base, "/api/state")
    assert s["behavior"]["state"] == "stopped" and not s["behavior"]["active"]
