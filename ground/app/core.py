"""App: one Station (one MAVLink link) shared by the gamepad, camera/follow, faces, voice, gestures, MCP and
the dashboard. Each input runs on its own thread and submits to the Station, which is thread-safe.

Everything optional is optional: a missing controller, camera, mic, Whisper or MediaPipe shows up as a
component status on the dashboard instead of stopping the app.
"""

from __future__ import annotations

import logging
import math
import threading
import time

from ground.arbiter import Command

log = logging.getLogger("wavelock.app")

WEB_ACTIONS = {"arm_takeoff", "land", "hold", "move", "yaw", "follow", "goto_person", "orbit", "stop_follow",
               "abort"}
NUDGE_FIELDS = ("dx", "dy", "dz", "yaw_deg")
MAX_VIDEO_W = 960


class BadRequest(ValueError):
    pass


class App:
    def __init__(self, station, perception=None, voice=None, gestures=None, gallery=None,
                 goto_target: str | None = None):
        self.station = station
        self.link = station.link
        self.perception = perception          # CameraPerception (or anything returning Perception)
        self.voice = voice                    # ground.voice.service.VoiceService
        self.gestures = gestures              # ground.gesture.service.GestureService
        self.gallery = gallery                # ground.faces.Gallery (names for "go to")
        self.goto_target = goto_target
        self.gamepad = None                   # GamepadController once attached
        self.components: dict[str, str] = {}
        self.mcp_url: str | None = None
        self.started = time.monotonic()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._mcp_server = None

    # ------------------------------------------------------------------ inputs
    def attach_gamepad(self, pad, hz: float = 50.0, push_to_talk: bool = False) -> None:
        """pad: object with .poll(t) -> gamepad Frame (ground.gamepad.live.Pad, or a fake in tests).
        push_to_talk: hold Create to talk into a mic on this machine."""
        from ground.gamepad.controller import GamepadController

        talk = self.voice.talk if push_to_talk and self.voice is not None else None
        self.gamepad = GamepadController(self.station, goto_target=self.goto_target, on_talk=talk)

        def loop():
            period = 1.0 / hz
            while not self._stop.is_set():
                t = time.monotonic()
                try:
                    f = pad.poll(t)
                    self.gamepad.update(f)
                    self.components["gamepad"] = "connected" if f.connected else "waiting for controller"
                except Exception as e:  # noqa: BLE001 - a flaky controller must not kill the app
                    self.components["gamepad"] = f"error: {e}"
                    log.exception("gamepad loop")
                    time.sleep(0.5)
                self._stop.wait(max(0.0, period - (time.monotonic() - t)))

        self._spawn(loop, "wavelock-gamepad")

    def start_mcp(self, host: str = "127.0.0.1", port: int = 8765) -> str:
        """MCP over streamable HTTP, sharing this app's Station (so the LLM goes through the same arbiter
        and priority lock as everyone else)."""
        import uvicorn

        from ground.mcp_server.server import build_server

        mcp = build_server(self.station)
        cfg = uvicorn.Config(mcp.streamable_http_app(), host=host, port=port, log_level="warning")
        self._mcp_server = uvicorn.Server(cfg)
        self._spawn(self._mcp_server.run, "wavelock-mcp")
        self.mcp_url = f"http://{host}:{port}/mcp"
        self.components["mcp"] = self.mcp_url
        return self.mcp_url

    def start_telemetry_log(self, hz_armed: float = 2.0, idle_every_s: float = 5.0) -> None:
        """Height, mode, position and battery into the session log (2 Hz armed, every 5 s on the ground,
        and on every mode/arm change), so the session report can draw how the drone actually flew."""
        def loop():
            last_t, last_key = 0.0, None
            while not self._stop.is_set():
                s, now = self.link.snapshot(), time.monotonic()
                key = (s.mode, s.armed)
                due = (1.0 / hz_armed) if s.armed else idle_every_s
                if key != last_key or now - last_t >= due:
                    ox, oy = self.station.takeoff_xy or (s.x, s.y)
                    self.station.log_record({
                        "t": time.time(), "kind": "telemetry", "mode": s.mode, "armed": s.armed,
                        "alt": round(s.alt, 3), "north": round(s.x - ox, 3), "east": round(s.y - oy, 3),
                        "yaw": round(s.yaw_deg, 1), "battery_v": s.battery_v, "flow_q": s.flow_quality})
                    last_t, last_key = now, key
                self._stop.wait(0.1)

        self._spawn(loop, "wavelock-telemetry-log")

    def log_report(self) -> str:
        from ground.logview import load, report_html

        p = self.station.log_path
        return report_html(load(p) if p.exists() else [], f"Wavelock — {p.name}")

    def _spawn(self, fn, name: str) -> None:
        t = threading.Thread(target=fn, daemon=True, name=name)
        t.start()
        self._threads.append(t)

    # ------------------------------------------------------------------ actions (dashboard)
    def command(self, body: dict) -> dict:
        action = body.get("action")
        if action not in WEB_ACTIONS:
            raise BadRequest(f"unknown action {action!r}")
        kw = {}
        for k in NUDGE_FIELDS:
            if k in body:
                try:
                    v = float(body[k])
                except (TypeError, ValueError):
                    raise BadRequest(f"{k} must be a number") from None
                if not math.isfinite(v):
                    raise BadRequest(f"{k} must be finite")
                kw[k] = v
        target = body.get("target")
        if target is not None:
            target = str(target).strip().lower()[:32] or None
        if action == "arm_takeoff" and body.get("confirmed") is not True:
            return {"accepted": False, "reason": "confirm: press Confirm to take off"}
        source = "abort" if action == "abort" else "pilot_ui"
        d = self.station.submit(Command(source=source, action=action, target=target,
                                        confirmed=action == "arm_takeoff", **kw), wait=False)
        return {"accepted": d.accepted, "reason": d.reason}

    def answer(self, body: dict) -> dict:
        """The pilot's answer to "Is this Andy?" from the dashboard."""
        yes = body.get("yes")
        if not isinstance(yes, bool):
            raise BadRequest("yes must be true or false")
        tid = body.get("track_id")
        if tid is not None and not isinstance(tid, int):
            raise BadRequest("track_id must be an integer")
        runner = self.station.behaviors
        if runner is None or not runner.answer(yes, tid):
            return {"accepted": False, "reason": "no question open"}
        return {"accepted": True, "reason": "yes: going to them" if yes else "no: keep looking"}

    def kill(self) -> dict:
        self.station.kill()
        return {"accepted": True, "reason": "motor kill (force disarm)"}

    # ------------------------------------------------------------------ state (dashboard)
    def state(self) -> dict:
        st, now = self.station, time.monotonic()
        s = self.link.snapshot()
        lim = st.arbiter.limits
        ox, oy = st.takeoff_xy or (s.x, s.y)
        hb_age = now - s.last_heartbeat_t if s.last_heartbeat_t else None
        flow_ready = s.flow_ok_since is not None and now - s.flow_ok_since >= lim.flow_good_window_s
        lock_src, lock_left = st.arbiter.lock_status()
        out = {
            "uptime_s": round(now - self.started),
            "link": {
                "connected": hb_age is not None and hb_age < lim.heartbeat_timeout_s * 1.5,
                "heartbeat_age_s": None if hb_age is None else round(hb_age, 2),
                "mode": s.mode, "armed": s.armed, "alt_m": round(s.alt, 2),
                "north_m": round(s.x - ox, 2), "east_m": round(s.y - oy, 2), "heading_deg": round(s.yaw_deg),
                "rangefinder_m": None if s.rangefinder_m is None else round(s.rangefinder_m, 2),
                "rangefinder_ok": s.rangefinder_ok, "flow_quality": s.flow_quality, "flow_ready": flow_ready,
                "origin_set": s.origin_set, "prearm_ok": s.prearm_ok,
                "battery_v": None if s.battery_v is None else round(s.battery_v, 2),
                "battery_pct": s.battery_pct,
            },
            "station": {
                "manual": st.manual_active, "taking_off": st.taking_off,
                "last_execution": list(st.last_execution) if st.last_execution else None,
                "lock": {"source": lock_src, "left_s": round(lock_left, 1)} if lock_src else None,
                "box_half_m": lim.box_half_xy_m, "alt_max_m": lim.alt_max_m,
            },
            "recent": list(st.recent)[-20:][::-1],
            "fc": list(getattr(self.link, "statustext", []))[-8:][::-1],
            "behavior": self._behavior_state(),
            "voice": self._voice_state(),
            "gesture": self.gestures.state() if self.gestures is not None else None,
            "gamepad": None if self.gamepad is None else {
                "status": self.components.get("gamepad", "starting"),
                "events": self.gamepad.events[-6:][::-1]},
            "faces": {"enrolled": sorted(self.gallery.people()) if self.gallery is not None else [],
                      "goto_default": self.goto_target},
            "video": None if self.perception is None else {
                "fps": round(getattr(self.perception, "fps", 0), 1)},
            "mcp": self.mcp_url,
            "components": dict(self.components),
        }
        return out

    def _behavior_state(self) -> dict | None:
        runner = self.station.behaviors
        if runner is None:
            return None
        s = runner.status
        return {"active": runner.active, "behavior": s.behavior, "state": s.state, "target": s.target,
                "track_id": s.track_id, "detail": s.detail,
                "distance_m": None if s.distance_m is None else round(s.distance_m, 2),
                "bearing_deg": None if s.bearing_deg is None else round(s.bearing_deg),
                "people": len(s.tracks), "events": runner.events[-6:][::-1], "question": s.question}

    def _voice_state(self) -> dict | None:
        v = self.voice
        if v is None:
            return None
        return {"stt": v.stt_status, "listening": v.listening, "history": list(v.history)[-8:][::-1],
                "llm": v.vc.llm is not None}

    # ------------------------------------------------------------------ video (dashboard)
    def video_frame(self):
        """Newest drone-camera frame with person boxes / follow status drawn on, or None."""
        if self.perception is None:
            return None
        p = self.perception()
        if p.frame is None:
            return None
        from ground.follow.live import draw

        runner = self.station.behaviors
        status = runner.status if runner is not None else None        # ids show while idle too
        return _fit(draw(p.frame.copy(), p, status, getattr(self.perception, "fps", 0.0)))

    def question_image(self):
        """The person the drone is asking about, cropped with some margin."""
        runner = self.station.behaviors
        crop = getattr(runner, "question_crop", None) if runner is not None else None
        if not crop or crop[0] is None:
            return None
        frame, d = crop
        H, W = frame.shape[:2]
        mx, my = d.w * 0.3, d.h * 0.1
        x0, x1 = max(0, int((d.x - mx) * W)), min(W, int((d.x + d.w + mx) * W))
        y0, y1 = max(0, int((d.y - my) * H)), min(H, int((d.y + d.h + my) * H))
        if x1 - x0 < 2 or y1 - y0 < 2:
            return None
        import cv2

        img = frame[y0:y1, x0:x1]
        scale = 320 / img.shape[0]
        return cv2.resize(img, (max(1, int(img.shape[1] * scale)), 320), interpolation=cv2.INTER_CUBIC)

    def gesture_frame(self):
        if self.gestures is None or self.gestures.frame is None:
            return None
        return _fit(self.gestures.frame)

    # ------------------------------------------------------------------ lifecycle
    def close(self) -> None:
        self._stop.set()
        runner = self.station.behaviors
        if runner is not None:
            runner.stop("app closing")
            if hasattr(runner, "unwatch"):
                runner.unwatch()
        if self._mcp_server is not None:
            self._mcp_server.should_exit = True
        for t in self._threads:
            t.join(timeout=2)
        if self.gestures is not None:
            self.gestures.close()
        if self.perception is not None and hasattr(self.perception, "close"):
            self.perception.close()


def _fit(frame):
    import cv2

    h, w = frame.shape[:2]
    if w <= MAX_VIDEO_W:
        return frame
    return cv2.resize(frame, (MAX_VIDEO_W, int(h * MAX_VIDEO_W / w)), interpolation=cv2.INTER_AREA)
