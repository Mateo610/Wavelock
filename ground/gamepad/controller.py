"""Gamepad -> Station state machine. Pure logic (no pygame), so it is unit-tested with fake frames.

Buttons (PlayStation names, SDL names in brackets):
  L1 + R1 together  [leftshoulder + rightshoulder]  KILL: motors stop instantly (any mode, any time)
  hold X 1.5 s      [a]                             take off (only when disarmed; the hold IS the confirm)
  O                 [b]                             land
  []                [x]                             hold: brake in GUIDED (also leaves manual)
  /\\               [y]                             toggle manual sticks (LOITER) <-> GUIDED hold
  Options           [start]                         follow the person in view on/off (needs a camera)
  hold Create       [back]                          push-to-talk (voice, in the single ground app)
Sticks only fly the drone in manual mode. Losing the controller in manual -> hold (brake in GUIDED).
"""

from __future__ import annotations

import logging
import threading
from collections.abc import Callable
from dataclasses import dataclass, field

from ground.arbiter import Command
from ground.gamepad.mapping import DEFAULT_TUNING, StickTuning, soft_box, sticks_to_pwm

log = logging.getLogger("wavelock.gamepad")

TAKEOFF_HOLD_S = 1.5
STALE_S = 0.5              # no fresh controller frame for this long = treat as disconnected


@dataclass
class Frame:
    t: float
    connected: bool = True
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    buttons: frozenset[str] = field(default_factory=frozenset)   # {"a","b","x","y","leftshoulder",...}


def _background(fn: Callable[[], None]) -> None:
    threading.Thread(target=fn, daemon=True).start()


class GamepadController:
    def __init__(self, station, tuning: StickTuning = DEFAULT_TUNING, runner=_background,
                 goto_target: str | None = None, on_talk: Callable[[bool], None] | None = None):
        self.station = station
        self.goto_target = goto_target.lower() if goto_target else None   # Options = go to this person
        self.on_talk = on_talk             # push-to-talk: called True on Create press, False on release
        self.tuning = tuning
        self.runner = runner               # takeoff blocks ~10-20 s: run it off the input loop
        self._prev: frozenset[str] = frozenset()
        self._a_down_since: float | None = None
        self._takeoff_sent = False
        self._busy = threading.Event()     # takeoff in progress
        self._last_frame_t: float | None = None
        self.last_pwm: tuple[int, int, int, int] | None = None
        self.events: list[str] = []        # human-readable log of what happened (UI + tests)

    # ------------------------------------------------------------------ main entry
    def update(self, f: Frame) -> None:
        if not f.connected:
            if self.on_talk is not None and "back" in self._prev:
                self.on_talk(False)
            self._lost("controller disconnected")
            self._prev = frozenset()
            self._a_down_since = None
            return
        self._last_frame_t = f.t
        pressed = f.buttons - self._prev
        held = f.buttons

        # KILL first, before anything else can run this frame
        if {"leftshoulder", "rightshoulder"} <= held and not {"leftshoulder", "rightshoulder"} <= self._prev:
            self.station.kill()
            self._event("KILL")
            self._prev = f.buttons
            return

        if self.on_talk is not None:
            if "back" in pressed:
                self.on_talk(True)
            elif "back" in self._prev - f.buttons:
                self.on_talk(False)

        if "b" in pressed:
            self._submit("land")
        elif "x" in pressed:
            self._submit("hold")
        elif "y" in pressed:
            if self.station.manual_active:
                self._submit("hold")
            else:
                self._submit("manual")
        elif "start" in pressed:
            runner = getattr(self.station, "behaviors", None)
            if runner is not None and runner.active:
                self._submit("stop_follow")
            elif self.goto_target:
                self._submit("goto_person", target=self.goto_target)
            else:
                self._submit("follow")

        self._takeoff_hold(f, held)

        if self.station.manual_active:
            pwm = sticks_to_pwm(f.lx, f.ly, f.rx, f.ry, self.tuning)
            s = self.station.link.snapshot()
            center = self.station.takeoff_xy or (s.x, s.y)
            roll, pitch = soft_box(pwm[0], pwm[1], (s.x, s.y), center, s.yaw_deg,
                                   self.station.arbiter.limits.box_half_xy_m)
            pwm = (roll, pitch, pwm[2], pwm[3])
            if self.station.manual_sticks(*pwm):
                self.last_pwm = pwm
            else:
                self._event("manual ended by the drone (mode change / failsafe)")
        self._prev = f.buttons

    def check_stale(self, now: float) -> None:
        """Call from the input loop even when no frame arrived (frozen USB, Bluetooth dropout)."""
        if self._last_frame_t is not None and now - self._last_frame_t > STALE_S:
            self._lost(f"no controller input for {now - self._last_frame_t:.1f} s")

    # ------------------------------------------------------------------ helpers
    def _lost(self, why: str) -> None:
        if self.station.manual_active:
            self._event(f"{why} -> hold")
            self._submit("hold")

    def _takeoff_hold(self, f: Frame, held: frozenset[str]) -> None:
        if "a" not in held:
            self._a_down_since, self._takeoff_sent = None, False
            return
        if self._a_down_since is None:
            self._a_down_since = f.t
        if (not self._takeoff_sent and f.t - self._a_down_since >= TAKEOFF_HOLD_S
                and not self.station.link.snapshot().armed and not self._busy.is_set()):
            self._takeoff_sent = True
            self._busy.set()

            def go():
                try:
                    self._submit("arm_takeoff", confirmed=True)
                finally:
                    self._busy.clear()

            self._event("takeoff requested (X held)")
            self.runner(go)

    def _submit(self, action: str, confirmed: bool = False, target: str | None = None) -> None:
        if self._busy.is_set() and action not in ("arm_takeoff", "land"):
            self._event(f"{action}: ignored, takeoff in progress (O = land, L1+R1 = kill)")
            return
        d = self.station.submit(Command(source="pilot_ui", action=action, confirmed=confirmed, target=target))
        self._event(f"{action}: {'OK' if d.accepted else 'REFUSED'} - {d.reason}")

    def _event(self, msg: str) -> None:
        self.events.append(msg)
        log.info(msg)
