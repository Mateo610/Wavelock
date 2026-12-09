"""The single ground process: shared thread-safe Station, dashboard API (auth, commands, voice, video),
gamepad + push-to-talk, MCP on the same Station. A fake link stands in for the drone."""

import json
import socket
import threading
import time
import urllib.error
import urllib.request

import numpy as np
import pytest

from ground.app import App
from ground.app.web import DashboardServer, load_token
from ground.arbiter import Command, VehicleState
from ground.follow import BehaviorRunner, Detection, Perception
from ground.gamepad import Frame, GamepadController
from ground.station import Station
from ground.voice.service import VoiceService

TOKEN = "test-token-0123456789abcdef"


class FakeLink:
    def __init__(self, armed=True):
        now = time.monotonic()
        self.state = VehicleState(last_heartbeat_t=now, mode="GUIDED" if armed else "LOITER", armed=armed,
                                  z=-1.0, flow_quality=200, flow_ok_since=now - 5, rangefinder_m=1.0,
                                  rangefinder_ok=True, origin_set=True, battery_v=7.9, battery_pct=80)
        self.calls = []
        self.statustext = ["EKF3 IMU0 is using optical flow"]
        self.takeoff_gate = threading.Event()     # takeoff_assisted blocks until this or its cancel is set

    def snapshot(self):
        self.state.last_heartbeat_t = time.monotonic()
        return self.state.model_copy()

    def wait_for(self, pred, timeout, poll=0.05):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred(self.snapshot()):
                return True
            time.sleep(poll)
        return False

    def takeoff_assisted(self, alt, handover_alt=0.5, cancel=None):
        self.calls.append(("takeoff_assisted", (alt,)))
        while not self.takeoff_gate.is_set():
            if cancel is not None and cancel.is_set():
                return False, "takeoff cancelled"
            time.sleep(0.01)
        self.state.armed, self.state.mode = True, "GUIDED"
        return True, "airborne in GUIDED"

    def __getattr__(self, name):
        def rec(*a, **k):
            self.calls.append((name, a))
            if name == "land":
                self.state.mode = "LAND"
        return rec

    def called(self, name):
        return [c for c in self.calls if c[0] == name]


class FakeCamera:
    def __init__(self):
        self.fps = 25.0
        self.frame = np.full((720, 1280, 3), 80, np.uint8)
        self.dets = []

    def __call__(self):
        return Perception(t=time.monotonic(), detections=list(self.dets), frame=self.frame)


class FakeSTT:
    def __init__(self, text):
        self.text = text
        self.got = None

    def transcribe(self, audio):
        self.got = audio
        return self.text


def until(pred, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def rig(tmp_path):
    link = FakeLink()
    st = Station(link, log_path=tmp_path / "d.jsonl")
    st.takeoff_xy = (0.0, 0.0)
    cam = FakeCamera()
    st.behaviors = BehaviorRunner(st, cam, hz=50, lost_timeout_s=0.3, acquire_timeout_s=0.5)
    stt = FakeSTT("hold")
    voice = VoiceService(st, transcriber_factory=lambda: stt).load(background=False)
    app = App(st, perception=cam, voice=voice)
    srv = DashboardServer(app, "127.0.0.1", 0, TOKEN)
    threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    yield app, link, base, stt, cam
    srv.shutdown()
    app.close()


def req(base, path, body=None, raw=None, token=TOKEN, csrf=True, headers=None):
    h = dict(headers or {})
    if token:
        h["X-Wavelock-Token"] = token
    data = None
    if body is not None or raw is not None:
        data = raw if raw is not None else json.dumps(body).encode()
        h.setdefault("Content-Type", "application/json")
        if csrf:
            h["X-Wavelock"] = "1"
    method = "POST" if data is not None else "GET"
    r = urllib.request.Request(base + path, data=data, headers=h, method=method)
    try:
        with urllib.request.urlopen(r, timeout=5) as resp:
            return resp.status, json.loads(resp.read() or b"{}")
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


# ------------------------------------------------------------------ auth
def test_everything_needs_the_token(rig):
    _, link, base, *_ = rig
    assert req(base, "/api/state", token=None)[0] == 401
    assert req(base, "/api/state", token="wrong")[0] == 401
    assert req(base, "/api/command", {"action": "land"}, token=None)[0] == 401
    assert not link.called("land")


def test_post_needs_the_csrf_header(rig):
    _, link, base, *_ = rig
    assert req(base, "/api/command", {"action": "land"}, csrf=False)[0] == 403
    assert not link.called("land")


def test_token_url_sets_a_cookie_and_cleans_the_address_bar(rig):
    _, _, base, *_ = rig

    class NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, *a, **k):
            return None

    opener = urllib.request.build_opener(NoRedirect)
    with pytest.raises(urllib.error.HTTPError) as e:
        opener.open(f"{base}/?token={TOKEN}")
    assert e.value.code == 303 and e.value.headers["Location"] == "/"
    cookie = e.value.headers["Set-Cookie"]
    assert "HttpOnly" in cookie and "SameSite=Strict" in cookie
    r = urllib.request.Request(base + "/", headers={"Cookie": cookie.split(";")[0]})
    with urllib.request.urlopen(r, timeout=5) as resp:
        assert b"WAVELOCK" in resp.read()


def test_token_survives_restarts(tmp_path):
    p = tmp_path / "tok"
    t1 = load_token(p)
    assert load_token(p) == t1 and len(t1) >= 16 and (p.stat().st_mode & 0o777) == 0o600


# ------------------------------------------------------------------ state + commands
def test_state_has_what_the_dashboard_shows(rig):
    _, _, base, *_ = rig
    code, s = req(base, "/api/state")
    assert code == 200
    assert s["link"]["connected"] and s["link"]["mode"] == "GUIDED" and s["link"]["battery_v"] == 7.9
    assert s["link"]["flow_ready"] and s["behavior"]["state"] == "idle"
    assert s["voice"]["stt"] == "ready" and s["video"]["fps"] == 25.0
    assert s["fc"] == ["EKF3 IMU0 is using optical flow"]


def test_buttons_go_through_the_arbiter(rig):
    _, link, base, *_ = rig
    code, d = req(base, "/api/command", {"action": "move", "dx": 0.5})
    assert code == 200 and d["accepted"] and link.called("move_body")
    time.sleep(0.55)                                                  # discrete-command rate limit
    code, d = req(base, "/api/command", {"action": "move", "dx": 5})
    assert not d["accepted"] and "step" in d["reason"]
    code, s = req(base, "/api/state")
    assert [r["action"] for r in s["recent"][:2]] == ["move", "move"]
    assert s["station"]["lock"]["source"] == "pilot_ui"


@pytest.mark.parametrize("body", [{"action": "arm"}, {"action": "move", "dx": "far"},
                                  {"action": "move", "dx": float("nan")}, ["land"]])
def test_bad_requests_are_rejected(rig, body):
    _, link, base, *_ = rig
    raw = json.dumps(body).encode()
    assert req(base, "/api/command", raw=raw)[0] == 400
    assert link.calls == []


def test_takeoff_needs_the_confirm_click_and_does_not_block(rig):
    _, link, base, *_ = rig
    link.state.armed, link.state.mode = False, "LOITER"
    d = req(base, "/api/command", {"action": "arm_takeoff"})[1]
    assert not d["accepted"] and not link.called("takeoff_assisted")
    t0 = time.monotonic()
    d = req(base, "/api/command", {"action": "arm_takeoff", "confirmed": True})[1]
    assert d["accepted"] and time.monotonic() - t0 < 1.0             # answered while still climbing
    assert until(lambda: link.called("takeoff_assisted"))
    assert req(base, "/api/state")[1]["station"]["taking_off"]
    link.takeoff_gate.set()
    assert until(lambda: link.state.armed)


def test_land_cancels_a_takeoff_in_progress(rig):
    app, link, base, *_ = rig
    link.state.armed, link.state.mode = False, "LOITER"
    req(base, "/api/command", {"action": "arm_takeoff", "confirmed": True})
    assert until(lambda: app.station.taking_off)
    link.state.armed = True                                           # it had armed and started climbing
    d = req(base, "/api/command", {"action": "land"})[1]
    assert d["accepted"] and link.called("land")
    assert not app.station.taking_off
    assert until(lambda: app.station.last_execution == (False, "takeoff cancelled"))
    assert link.state.mode == "LAND"                                  # the cancelled takeoff changed nothing


def test_kill_from_the_dashboard(rig):
    _, link, base, *_ = rig
    assert req(base, "/api/kill", {})[1]["accepted"]
    assert link.called("disarm")


def test_follow_from_the_dashboard_and_land_stops_it_fast(rig):
    app, link, base, _, cam = rig
    cam.dets = [Detection(x=0.45, y=0.2, w=0.1, h=0.7, score=0.9)]
    assert req(base, "/api/command", {"action": "follow"})[1]["accepted"]
    assert until(lambda: app.station.behaviors.status.state == "following")
    t0 = time.monotonic()
    assert req(base, "/api/command", {"action": "land"})[1]["accepted"]
    assert time.monotonic() - t0 < 0.5
    assert until(lambda: not app.station.behaviors.active)
    n = len(link.called("velocity_body"))
    time.sleep(0.2)
    assert len(link.called("velocity_body")) == n                     # nothing more after the land


# ------------------------------------------------------------------ voice
def test_typed_voice_command(rig):
    _, link, base, *_ = rig
    code, r = req(base, "/api/say", {"text": "land"})
    assert code == 200 and r["results"][0]["accepted"] and link.called("land")
    assert req(base, "/api/state")[1]["voice"]["history"][0]["heard"] == "land"


def test_typed_takeoff_still_needs_spoken_confirm(rig):
    _, link, base, *_ = rig
    link.state.armed, link.state.mode = False, "LOITER"
    r = req(base, "/api/say", {"text": "take off"})[1]
    assert r["results"] == [] and "confirm" in r["reply"].lower()
    r = req(base, "/api/say", {"text": "confirm"})[1]
    assert r["results"][0]["accepted"]
    assert until(lambda: link.called("takeoff_assisted"))
    link.takeoff_gate.set()


def test_laptop_mic_clip_is_resampled_and_transcribed(rig):
    _, link, base, stt, _ = rig
    audio = (0.1 * np.sin(np.linspace(0, 400, 48000))).astype("<f4")    # 1 s at 48 kHz
    code, r = req(base, "/api/audio", raw=audio.tobytes(),
                  headers={"Content-Type": "application/octet-stream", "X-Sample-Rate": "48000"})
    assert code == 200 and r["heard"] == "hold" and r["results"][0]["accepted"]
    assert len(stt.got) == 16000 and link.called("hold")


def test_audio_must_be_float32(rig):
    _, _, base, *_ = rig
    assert req(base, "/api/audio", raw=b"abc", headers={"Content-Type": "application/octet-stream"})[0] == 400


# ------------------------------------------------------------------ video
def test_video_is_mjpeg_with_the_overlay(rig):
    _, _, base, *_ = rig
    r = urllib.request.Request(base + "/video.mjpg", headers={"X-Wavelock-Token": TOKEN})
    with urllib.request.urlopen(r, timeout=5) as resp:
        assert resp.headers["Content-Type"].startswith("multipart/x-mixed-replace")
        head = resp.read(200)
    assert head.startswith(b"--frame\r\nContent-Type: image/jpeg") and b"\xff\xd8" in head


# ------------------------------------------------------------------ gamepad inside the app
class ScriptedPad:
    def __init__(self):
        self.buttons = frozenset()

    def poll(self, t):
        return Frame(t=t, buttons=self.buttons)


def test_gamepad_runs_in_the_app_and_shares_the_station(rig):
    app, link, base, *_ = rig
    pad = ScriptedPad()
    app.attach_gamepad(pad)
    assert until(lambda: app.components.get("gamepad") == "connected")
    pad.buttons = frozenset({"b"})                                    # O = land
    assert until(lambda: link.called("land"))
    pad.buttons = frozenset()
    assert until(lambda: req(base, "/api/state")[1]["gamepad"]["events"][:1] == ["land: OK - land: ok"])


def test_push_to_talk_on_create(tmp_path):
    talk = []
    gc = GamepadController(Station(FakeLink(), log_path=tmp_path / "d.jsonl"), on_talk=talk.append)
    for t, b in [(0.0, set()), (0.1, {"back"}), (0.2, {"back"}), (0.3, set())]:
        gc.update(Frame(t=t, buttons=frozenset(b)))
    assert talk == [True, False]
    gc.update(Frame(t=0.4, buttons=frozenset({"back"})))
    gc.update(Frame(t=0.5, connected=False))                         # unplugged mid-sentence
    assert talk == [True, False, True, False]


# ------------------------------------------------------------------ MCP on the shared station
def test_mcp_shares_the_station_and_its_priority_lock(rig):
    pytest.importorskip("mcp")
    import asyncio

    from mcp import Client

    app, link, base, *_ = rig
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    url = app.start_mcp("127.0.0.1", port)
    assert until(lambda: _port_open(port))
    req(base, "/api/command", {"action": "hold"})                    # pilot just took control

    async def go():
        async with Client(url) as c:
            r = await c.call_tool("move", {"forward_m": 0.5})
            return r.structured_content or json.loads(r.content[0].text)

    out = asyncio.run(go())
    assert out["accepted"] is False and "priority: pilot_ui" in out["reason"]
    assert any(r["source"] == "mcp" for r in req(base, "/api/state")[1]["recent"])


def _port_open(port):
    with socket.socket() as s:
        return s.connect_ex(("127.0.0.1", port)) == 0


# ------------------------------------------------------------------ station concurrency
def test_many_threads_submitting_at_once_stay_consistent(tmp_path):
    link = FakeLink()
    st = Station(link, log_path=tmp_path / "d.jsonl")
    st.takeoff_xy = (0.0, 0.0)
    out = []

    def spam(src):
        for _ in range(30):
            out.append(st.submit(Command(source=src, action="hold")))

    threads = [threading.Thread(target=spam, args=(s,)) for s in ("voice", "mcp", "gesture", "pilot_ui")]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert len(out) == 120 and all(d.accepted for d in out)
    assert len((tmp_path / "d.jsonl").read_text().splitlines()) == 120


# ------------------------------------------------------------------ "Is this Andy?"
def _maybe_andy(cam):
    cam.dets = [Detection(x=0.45, y=0.2, w=0.1, h=0.7, score=0.9, maybe=("andy", 0.41))]


def test_question_card_image_and_yes_from_the_dashboard(rig):
    app, link, base, _, cam = rig
    _maybe_andy(cam)
    assert req(base, "/api/command", {"action": "goto_person", "target": "andy"})[1]["accepted"]
    assert until(lambda: req(base, "/api/state")[1]["behavior"]["question"] is not None)
    q = req(base, "/api/state")[1]["behavior"]["question"]
    assert q["name"] == "andy" and q["score"] == 0.41
    r = urllib.request.Request(base + "/question.jpg", headers={"X-Wavelock-Token": TOKEN})
    with urllib.request.urlopen(r, timeout=5) as resp:
        assert resp.headers["Content-Type"] == "image/jpeg" and resp.read(2) == b"\xff\xd8"
    assert req(base, "/api/answer", {"yes": "maybe"})[0] == 400
    d = req(base, "/api/answer", {"yes": True, "track_id": q["track_id"]})[1]
    assert d["accepted"]
    assert until(lambda: req(base, "/api/state")[1]["behavior"]["state"] == "following")
    assert req(base, "/api/answer", {"yes": True})[1]["accepted"] is False        # nothing open now
    app.station.behaviors.stop("test")


def test_spoken_no_answers_the_question(rig):
    app, link, base, _, cam = rig
    _maybe_andy(cam)
    req(base, "/api/command", {"action": "goto_person", "target": "andy"})
    assert until(lambda: app.station.behaviors.status.question is not None)
    r = req(base, "/api/say", {"text": "No."})[1]
    assert r["results"][0]["action"] == "answer" and "keep looking" in r["reply"]
    assert until(lambda: app.station.behaviors.status.question is None)
    assert app.station.behaviors.status.state in ("searching", "lost")
    app.station.behaviors.stop("test")


def test_question_jpg_404_when_nothing_is_asked(rig):
    _, _, base, *_ = rig
    assert req(base, "/question.jpg")[0] == 404


def test_session_log_page_and_telemetry_logging(rig):
    app, link, base, *_ = rig
    app.start_telemetry_log(hz_armed=20)
    req(base, "/api/command", {"action": "hold"})
    assert until(lambda: sum('"kind": "telemetry"' in ln
                             for ln in app.station.log_path.read_text().splitlines()) >= 3)
    r = urllib.request.Request(base + "/logs", headers={"X-Wavelock-Token": TOKEN})
    with urllib.request.urlopen(r, timeout=5) as resp:
        page = resp.read().decode()
    assert "Height (m) over the session" in page and '"action":"hold"' in page
    assert req(base, "/logs", token=None)[0] == 401
