"""Follow / go-to-person behaviours: perception -> tracker -> controller -> arbiter -> drone.

Started by the station when the arbiter accepts `follow` or `goto_person` (from voice, gamepad, MCP or
gestures). Its velocity commands go back through the arbiter as source "follow" (lowest priority,
clamped, box-checked). It stops itself on lost target / arrival, and the station stops it on any
land / hold / stop_follow / abort / kill / manual.
"""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field

from ground.arbiter import Command
from ground.follow.controller import FollowController
from ground.follow.tracker import Tracker
from ground.follow.types import Detection, Track

log = logging.getLogger("wavelock.follow")


@dataclass
class Perception:
    t: float
    detections: list[Detection]
    frame: object = None                 # BGR image when it came from a real camera (for the UI)


@dataclass
class Status:
    state: str = "idle"                  # idle | acquiring | following | searching | arrived | lost | stopped
    behavior: str | None = None
    target: str | None = None
    track_id: int | None = None
    distance_m: float | None = None
    bearing_deg: float | None = None
    detail: str = ""
    tracks: list[Track] = field(default_factory=list)


class BehaviorRunner:
    def __init__(self, station, perceive: Callable[[], Perception],
                 controller: FollowController | None = None,
                 hz: float = 10.0, lost_timeout_s: float = 1.5, acquire_timeout_s: float = 3.0,
                 search_yaw_rate: float = 25.0, arrive_hold_s: float = 1.0):
        self.station = station
        self.perceive = perceive
        self.ctl = controller or FollowController()
        self.period = 1.0 / hz
        self.lost_timeout_s = lost_timeout_s
        self.acquire_timeout_s = acquire_timeout_s
        self.search_yaw_rate = search_yaw_rate
        self.arrive_hold_s = arrive_hold_s
        self.status = Status()
        self.events: list[str] = []
        self.last_perception: Perception | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._ended = True                   # this run's end has been recorded (status + event)

    # ------------------------------------------------------------------ control
    @property
    def active(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def stopping(self) -> bool:
        return self._stop.is_set()

    def request_stop(self) -> None:
        """Non-blocking: the loop sends nothing more and exits at its next check."""
        self._stop.set()

    def start(self, name: str, target: str | None = None) -> None:
        target = (target or "").strip().lower() or None          # gallery names are lowercase
        if name == "follow" and target in ("me", "us", "the pilot"):
            target = "pilot"
        self.stop("replaced by a new behaviour")
        with self._lock:
            self._stop.clear()
            self._ended = False
            self.status = Status(state="acquiring" if name == "follow" else "searching",
                                 behavior=name, target=target)
            self.ctl.reset()
            self._thread = threading.Thread(target=self._run, args=(name, target), daemon=True,
                                            name=f"wavelock-{name}")
            self._thread.start()
        self._event(f"{name} started" + (f" ({target})" if target else ""))

    def stop(self, reason: str = "stopped") -> None:
        """Stop and wait for the loop to end. Safe to call any time, from any thread, more than once."""
        t = self._thread
        if t is None or self._ended:
            return
        if threading.current_thread() is t:          # our own final hold coming back through the station:
            return                                   # _finish already set the status and stop flag
        self._stop.set()
        t.join(timeout=2.0)
        if self._ended:                              # it finished on its own (arrived / lost) meanwhile
            return
        self._ended = True
        self.status.state, self.status.detail = "stopped", reason
        self._event(f"behaviour stopped: {reason}")

    # ------------------------------------------------------------------ loop
    def _run(self, name: str, target: str | None) -> None:
        tracker = Tracker()
        locked: int | None = None
        t_start = time.monotonic()
        last_seen = t_start
        arrived_since: float | None = None
        searched = 0.0
        prev_yaw: float | None = None
        while not self._stop.is_set():
            tick = time.monotonic()
            s = self.station.link.snapshot()
            if not s.armed or s.mode != "GUIDED":
                self._finish("stopped", f"drone left GUIDED (mode {s.mode}, armed {s.armed})", hold=False)
                return
            p = self.perceive()
            self.last_perception = p
            tracks = tracker.update(p.detections, p.t)
            self.status.tracks = tracks

            tr = self._select(tracks, locked, name, target)
            if tr is not None:
                if locked != tr.id:
                    self._event(f"locked on track {tr.id}" + (f" ({tr.name})" if tr.name else ""))
                locked, last_seen = tr.id, tick
                cmd = self.ctl.step(tr.det, s.alt)
                self.status.state, self.status.track_id = "following", tr.id
                self.status.distance_m, self.status.bearing_deg = cmd.distance_m, cmd.bearing_deg
                self._send(cmd.vx, cmd.yaw_rate, tr.det.score)
                if name == "goto_person":
                    close = (cmd.distance_m is not None
                             and abs(cmd.distance_m - self.ctl.g.distance_m) < self.ctl.g.deadband_m + 0.1
                             and abs(cmd.bearing_deg) < 8)
                    arrived_since = (arrived_since or tick) if close else None
                    if arrived_since and tick - arrived_since >= self.arrive_hold_s:
                        self._finish("arrived", f"reached {target}")
                        return
            elif locked is not None and name == "follow":
                if tick - last_seen > self.lost_timeout_s:
                    self._finish("lost", f"lost sight of track {locked} for {self.lost_timeout_s:.1f} s")
                    return
                self._send(0.0, 0.0, 1.0)                            # brake while we wait to re-acquire
            elif name == "follow":
                if tick - t_start > self.acquire_timeout_s:
                    named = target not in (None, "pilot")
                    self._finish("lost", f"{target} not in view" if named else "nobody in view to follow")
                    return
                self._send(0.0, 0.0, 1.0)
            else:                                                    # goto_person: turn to look for them
                if prev_yaw is not None:
                    searched += abs((s.yaw_deg - prev_yaw + 540) % 360 - 180)
                prev_yaw = s.yaw_deg
                if searched >= 360:
                    self._finish("lost", f"turned a full circle, {target} not found")
                    return
                self.status.state = "searching"
                self._send(0.0, self.search_yaw_rate, 1.0)
            self._stop.wait(max(0.0, self.period - (time.monotonic() - tick)))

    def _select(self, tracks: list[Track], locked: int | None, name: str, target: str | None) -> Track | None:
        if locked is not None:
            for tr in tracks:
                if tr.id == locked:
                    return tr
            if name == "follow":
                return None
        if name == "goto_person" or (name == "follow" and target not in (None, "pilot")):
            named = [tr for tr in tracks if tr.name == target]       # "follow Andy": only Andy will do
            return max(named, key=lambda tr: tr.det.area) if named else None
        stable = [tr for tr in tracks if tr.hits >= 3]
        if not stable:
            return None
        return max(stable, key=lambda tr: tr.det.area - abs(tr.det.cx - 0.5) * 0.2)   # biggest, near centre

    def _send(self, vx: float, yaw_rate: float, confidence: float) -> None:
        if self._stop.is_set():
            return
        d = self.station.submit(Command(source="follow", action="velocity", vx=vx, vy=0.0, vz=0.0,
                                        yaw_rate=yaw_rate, confidence=confidence))
        if not d.accepted:
            self.status.detail = d.reason

    def _finish(self, state: str, detail: str, hold: bool = True) -> None:
        self._ended = True
        self.status.state, self.status.detail = state, detail
        self._event(f"{state}: {detail}")
        self._stop.set()
        if hold:
            self.station.submit(Command(source="follow", action="hold"))

    def _event(self, msg: str) -> None:
        self.events.append(msg)
        log.info(msg)
