"""Follow / go-to-person behaviours: perception -> tracker -> controller -> arbiter -> drone.

Started by the station when the arbiter accepts `follow` or `goto_person` (from voice, gamepad, MCP or
gestures). Its velocity commands go back through the arbiter as source "follow" (lowest priority,
clamped, box-checked). It stops itself on lost target / arrival, and the station stops it on any
land / hold / stop_follow / abort / kill / manual.

Losing someone: the drone brakes and waits `lost_timeout_s` for them to come back (the tracker recognises
them by their clothes when they step out from behind the couch). Then it holds, and if nobody takes over
within `land_after_lost_s`, it lands.

"Is this Andy?": when looking for Andy and the face matcher only thinks someone MIGHT be Andy, the drone
holds and asks (dashboard card or "yes"/"no" by voice). It never approaches an unconfirmed match; no
answer within `ask_timeout_s` counts as no.

Faces are only readable within ~2 m. So "go to Andy", when nobody in view is Andy (or might be), flies
up to each unknown person in turn (nearest first, up to `max_checks`) to see their face, then turns to
look for more people, up to a full circle.

Lock-on ("follow me" without saying it): while no behaviour runs, `watch()` keeps tracking everyone in
view. Whoever holds a hand above their head for `wave_hold_s` gets followed (needs the drone flying in
GUIDED; goes through the arbiter as a gesture). Saying "follow me" also prefers someone with a hand up.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field

from ground.arbiter import Command
from ground.follow.controller import FollowController, distance_m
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
    question: dict | None = None         # {"track_id", "name", "score"} while asking "Is this Andy?"


class BehaviorRunner:
    def __init__(self, station, perceive: Callable[[], Perception],
                 controller: FollowController | None = None,
                 hz: float = 10.0, lost_timeout_s: float = 6.0, acquire_timeout_s: float = 3.0,
                 search_yaw_rate: float = 25.0, arrive_hold_s: float = 1.0, ask_timeout_s: float = 15.0,
                 land_after_lost_s: float | None = 30.0, tracker_factory=Tracker,
                 max_checks: int = 5, check_hold_s: float = 1.5):
        self.station = station
        self.perceive = perceive
        self.ctl = controller or FollowController()
        self.period = 1.0 / hz
        self.lost_timeout_s = lost_timeout_s
        self.acquire_timeout_s = acquire_timeout_s
        self.ask_timeout_s = ask_timeout_s
        self.land_after_lost_s = land_after_lost_s
        self.tracker_factory = tracker_factory
        self.orbit_speed = 0.25               # m/s sideways while circling
        self.orbit_max_s = 60.0
        self._orbit_dir = 1
        self.max_checks = max_checks          # "go to Andy": how many unknown people to fly up to and check
        self.check_hold_s = check_hold_s      # face-reading time once close and centred
        self.tracker: Tracker = tracker_factory()    # one for the session: ids and names persist
        self._track_lock = threading.Lock()
        self.wave_hold_s = 1.5
        self._watch_thread: threading.Thread | None = None
        self._watch_stop = threading.Event()
        self._waved: dict[int, float] = {}
        self.question_crop = None            # (frame, Detection) of the person we're asking about
        self._answer: tuple[int, bool] | None = None
        self._gen = 0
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

    def start(self, name: str, target: str | None = None, direction: int = 1) -> None:
        target = (target or "").strip().lower() or None          # gallery names are lowercase
        if name in ("follow", "orbit") and target in ("me", "us", "the pilot"):
            target = "pilot"
        self.stop("replaced by a new behaviour")
        with self._lock:
            self._stop.clear()
            self._ended = False
            self._gen += 1
            self._answer = None
            self.question_crop = None
            self.status = Status(state="searching" if name == "goto_person" else "acquiring",
                                 behavior=name, target=target)
            self._orbit_dir = 1 if direction >= 0 else -1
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
    # ------------------------------------------------------------------ lock-on watcher
    def watch(self, hz: float = 5.0) -> None:
        """Track everyone while idle; a hand held up for `wave_hold_s` starts following that person."""
        if self._watch_thread is not None and self._watch_thread.is_alive():
            return
        self._watch_stop.clear()
        self._watch_thread = threading.Thread(target=self._watch, args=(1.0 / hz,), daemon=True,
                                              name="wavelock-watch")
        self._watch_thread.start()

    def unwatch(self) -> None:
        self._watch_stop.set()
        if self._watch_thread is not None:
            self._watch_thread.join(timeout=2)

    def _watch(self, period: float) -> None:
        warned = 0.0
        while not self._watch_stop.is_set():
            tick = time.monotonic()
            if not self.active:
                try:
                    p = self.perceive()
                    with self._track_lock:
                        tracks = None if self.active else self.tracker.update(p.detections, p.t)
                    if tracks is not None:
                        self.last_perception = p
                        self.status.tracks = tracks
                        warned = self._check_wave(tracks, p.t, tick, warned)
                except Exception:  # noqa: BLE001 - the watcher must never die
                    log.exception("watcher")
            self._watch_stop.wait(max(0.0, period - (time.monotonic() - tick)))

    def _check_wave(self, tracks, t: float, now: float, warned: float) -> float:
        for tr in tracks:
            if tr.hits < 3 or tr.raised_for(t) < self.wave_hold_s or now - self._waved.get(tr.id, -1e9) < 5:
                continue
            self._waved[tr.id] = now
            s = self.station.link.snapshot()
            who = tr.name or f"track {tr.id}"
            if not s.armed or s.mode != "GUIDED":
                if now - warned > 5:
                    self._event(f"{who} raised a hand, but the drone isn't flying in GUIDED")
                    warned = now
                continue
            self._event(f"{who} raised a hand: following them")
            d = self.station.submit(Command(source="gesture", action="follow", target=f"track:{tr.id}",
                                            confidence=0.9), wait=False)
            if not d.accepted:
                self._event(f"lock-on refused: {d.reason}")
            break
        return warned

    def answer(self, yes: bool, track_id: int | None = None) -> bool:
        """The pilot's answer to "Is this Andy?" (dashboard or voice). False if nothing was being asked."""
        q = self.status.question
        if q is None or (track_id is not None and track_id != q["track_id"]):
            return False
        self._answer = (q["track_id"], yes)
        return True

    def _run(self, name: str, target: str | None) -> None:
        tracker = self.tracker
        named = name == "goto_person" or (target not in (None, "pilot") and not target.startswith("track:"))
        locked: int | None = None
        asking_since: float | None = None
        self._checking: int | None = None
        self._checked: set[int] = set()
        self._orbit_turned, self._orbit_prev_yaw, self._orbit_reversed = 0.0, None, -1e9
        self._check_seen = self._check_since = None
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
            with self._track_lock:
                tracks = tracker.update(p.detections, p.t)
            self.status.tracks = tracks

            tr = self._select(tracks, locked, name, target)
            if tr is None and named:
                # someone might be Andy: stop and ask rather than guess (and never approach a maybe)
                if self._handle_question(tracker, tracks, target, p, tick, asking_since):
                    asking_since = asking_since or tick
                    self._send(0.0, 0.0, 1.0)
                    self._stop.wait(max(0.0, self.period - (time.monotonic() - tick)))
                    continue
                asking_since = None
                tr = self._select(tracks, locked, name, target)     # a "yes" names the track right away
            if tr is not None:
                if locked != tr.id:
                    self._event(f"locked on track {tr.id}" + (f" ({tr.name})" if tr.name else ""))
                locked, last_seen = tr.id, tick
                cmd = self.ctl.step(tr.det, s.alt)
                self.status.state, self.status.track_id = "following", tr.id
                self.status.distance_m, self.status.bearing_deg = cmd.distance_m, cmd.bearing_deg
                if name == "orbit":
                    if self._orbit_step(cmd, tr, s, tick, t_start):
                        return
                else:
                    self._send(cmd.vx, cmd.yaw_rate, tr.det.score)
                if name == "goto_person":
                    close = (cmd.distance_m is not None
                             and abs(cmd.distance_m - self.ctl.g.distance_m) < self.ctl.g.deadband_m + 0.1
                             and abs(cmd.bearing_deg) < 8)
                    arrived_since = (arrived_since or tick) if close else None
                    if arrived_since and tick - arrived_since >= self.arrive_hold_s:
                        self._finish("arrived", f"reached {target}")
                        return
            elif locked is not None and name in ("follow", "orbit"):
                if tick - last_seen > self.lost_timeout_s:
                    who = target if named else f"track {locked}"
                    self._finish("lost", f"lost sight of {who} for {self.lost_timeout_s:.0f} s")
                    return
                self.status.state = "reacquiring"
                self._send(0.0, 0.0, 1.0)                            # brake while we wait to re-acquire
            elif name in ("follow", "orbit"):
                if tick - t_start > self.acquire_timeout_s:
                    self._finish("lost", f"{target} not in view" if named else "nobody in view to follow")
                    return
                self._send(0.0, 0.0, 1.0)
            elif self._check_people(tracks, s, tick, target):      # goto: fly up to someone to see a face
                prev_yaw = None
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

    def _check_people(self, tracks, s, tick, target) -> bool:
        """'Go to Andy' and nobody in view is (maybe) Andy: approach unknown people to read their faces."""
        by_id = {t.id: t for t in tracks}
        if self._checking is not None:
            tid = self._checking
            t = by_id.get(tid)
            if t is None:
                if tick - self._check_seen > 1.0:
                    self._done_checking(tid, "lost sight of them")
                    return self._check_people(tracks, s, tick, target)
                self._send(0.0, 0.0, 1.0)
                return True
            self._check_seen = tick
            if t.name and t.name != target:
                self._done_checking(tid, f"that's {t.name}")
                return self._check_people(tracks, s, tick, target)
            cmd = self.ctl.step(t.det, s.alt)
            close = cmd.distance_m is None or cmd.distance_m <= self.ctl.g.distance_m + 0.3
            if close and abs(cmd.bearing_deg) < 10:
                self._check_since = self._check_since or tick
                if tick - self._check_since > self.check_hold_s:
                    self._done_checking(tid, "no face match")
                    return self._check_people(tracks, s, tick, target)
            else:
                self._check_since = None
            self.status.state, self.status.track_id = "checking", tid
            self.status.distance_m, self.status.bearing_deg = cmd.distance_m, cmd.bearing_deg
            self._send(cmd.vx, cmd.yaw_rate, t.det.score)
            return True
        if len(self._checked) >= self.max_checks:
            return False
        cands = [t for t in tracks
                 if t.id not in self._checked and not t.name and not t.maybe and t.hits >= 3]
        if not cands:
            return False
        t = max(cands, key=lambda t: t.det.area)                    # nearest first
        self._checking, self._check_seen, self._check_since = t.id, tick, None
        self.ctl.reset()
        d = distance_m(t.det, self.ctl.cam, s.alt)
        self._event(f"checking track {t.id}" + (f" at {d:.1f} m" if d else "") + f": is it {target}?")
        return True

    def _done_checking(self, tid: int, why: str) -> None:
        self._checked.add(tid)
        self._checking = None
        self.ctl.reset()
        self._event(f"track {tid}: {why}")

    def _handle_question(self, tracker, tracks, target, p, tick, asking_since) -> bool:
        """True while a question about `target` is open (the loop then holds still)."""
        q = self.status.question
        if q is None:
            maybes = [t for t in tracks if t.maybe == target]
            if not maybes:
                return False
            t = max(maybes, key=lambda t: t.det.area)
            score = t.det.maybe[1] if t.det.maybe else 0.0
            self.status.question = {"track_id": t.id, "name": target, "score": round(score, 2)}
            self.question_crop = (p.frame, t.det) if p.frame is not None else None
            self.status.state = "asking"
            self._event(f"asking: is track {t.id} {target}? (face score {score:.2f})")
            return True
        ans, self._answer = self._answer, None
        tid = q["track_id"]
        if ans is not None and ans[0] == tid:
            (tracker.confirm if ans[1] else tracker.reject)(tid, target)
            if not ans[1]:
                self._checked.add(tid)                               # they said no: don't go check them
            self._event(f"pilot: track {tid} {'IS' if ans[1] else 'is NOT'} {target}")
        elif asking_since is not None and tick - asking_since > self.ask_timeout_s:
            tracker.reject(tid, target)                              # no answer = don't approach
            self._checked.add(tid)
            self._event(f"no answer about track {tid}: not approaching")
        else:
            for t in tracks:                                         # keep the crop fresh while asking
                if t.id == tid and p.frame is not None:
                    self.question_crop = (p.frame, t.det)
            return True
        self.status.question = None
        self.question_crop = None
        return False

    def _select(self, tracks: list[Track], locked: int | None, name: str, target: str | None) -> Track | None:
        if locked is not None:
            for tr in tracks:
                if tr.id == locked:
                    return tr
            if name in ("follow", "orbit"):
                return None
        if target and target.startswith("track:"):                  # the person who waved
            return next((tr for tr in tracks if f"track:{tr.id}" == target), None)
        if name == "goto_person" or (name in ("follow", "orbit") and target not in (None, "pilot")):
            named = [tr for tr in tracks if tr.name == target]       # "follow Andy": only Andy will do
            return max(named, key=lambda tr: tr.det.area) if named else None
        stable = [tr for tr in tracks if tr.hits >= 3]
        if not stable:
            return None
        waving = [tr for tr in stable if tr.raised_for(tr.last_t) > 0]
        if waving:                                                   # "follow me" + hand up: that's me
            return max(waving, key=lambda tr: tr.raised_for(tr.last_t))
        return max(stable, key=lambda tr: tr.det.area - abs(tr.det.cx - 0.5) * 0.2)   # biggest, near centre

    def _send(self, vx: float, yaw_rate: float, confidence: float, vy: float = 0.0):
        if self._stop.is_set():
            return None
        d = self.station.submit(Command(source="follow", action="velocity", vx=vx, vy=vy, vz=0.0,
                                        yaw_rate=yaw_rate, confidence=confidence))
        if not d.accepted:
            self.status.detail = d.reason
        return d

    # ------------------------------------------------------------------ orbit
    def _orbit_step(self, cmd, tr, s, tick, t_start) -> bool:
        """Circle the person at the follow distance, facing them. True = finished.

        Sideways speed + the follow controller's distance/centring + a yaw feed-forward (to stay facing
        someone you're circling you have to turn at v/r). Slides only once settled at the right distance
        and centred. The safety box usually cuts a living-room orbit short: then it turns back and sweeps
        the other way, so you get an arc shot instead of a full circle."""
        g = self.ctl.g
        settled = (cmd.distance_m is not None and abs(cmd.distance_m - g.distance_m) < 0.45
                   and abs(cmd.bearing_deg) < 15)
        vy, ff = 0.0, 0.0
        if settled:
            vy = self._orbit_dir * self.orbit_speed
            ff = -self._orbit_dir * math.degrees(self.orbit_speed / max(cmd.distance_m, 0.5))
        if self._orbit_prev_yaw is not None and settled:
            self._orbit_turned += (s.yaw_deg - self._orbit_prev_yaw + 540) % 360 - 180
        self._orbit_prev_yaw = s.yaw_deg
        self.status.state = "orbiting" if settled else "following"
        d = self._send(cmd.vx, cmd.yaw_rate + ff, tr.det.score, vy=vy)
        if (vy and d is not None and d.accepted and d.sent and d.sent.get("vy") == 0.0
                and tick - self._orbit_reversed > 2.0):
            self._orbit_dir *= -1                                   # the safety box: sweep back
            self._orbit_reversed = tick
            self._event(f"orbit: reached the edge of the safety box, turning back "
                        f"({abs(self._orbit_turned):.0f}° so far)")
        if abs(self._orbit_turned) >= 360:
            self._finish("done", "orbited a full circle")
            return True
        if tick - t_start > self.orbit_max_s:
            self._finish("done", f"orbit time up ({abs(self._orbit_turned):.0f}° net)")
            return True
        return False

    def _finish(self, state: str, detail: str, hold: bool = True) -> None:
        self._ended = True
        self.status.question = None
        self.question_crop = None
        if state == "lost" and self.land_after_lost_s is not None:
            detail += f"; holding, landing in {self.land_after_lost_s:.0f} s unless someone takes over"
        self.status.state, self.status.detail = state, detail
        self._event(f"{state}: {detail}")
        self._stop.set()
        if hold:
            self.station.submit(Command(source="follow", action="hold"))
        if state == "lost" and self.land_after_lost_s is not None:
            gen, t_lost = self._gen, time.monotonic()
            threading.Thread(target=self._land_if_idle, args=(gen, t_lost), daemon=True,
                             name="wavelock-lost-land").start()

    def _land_if_idle(self, gen: int, t_lost: float) -> None:
        """Nobody to follow and nobody flying: don't hover until the battery runs out."""
        end = t_lost + self.land_after_lost_s
        while time.monotonic() < end:
            time.sleep(min(0.2, max(0.0, end - time.monotonic())))
            if gen != self._gen:
                return                                   # a new behaviour started
        if getattr(self.station, "last_command_t", 0.0) > t_lost or self.active:
            return                                       # someone gave a command since: they're flying
        s = self.station.link.snapshot()
        if not s.armed or s.mode != "GUIDED" or getattr(self.station, "manual_active", False):
            return
        self._event(f"nobody took over for {self.land_after_lost_s:.0f} s after losing the target: landing")
        self.station.submit(Command(source="follow", action="land"))

    def _event(self, msg: str) -> None:
        self.events.append(msg)
        log.info(msg)
