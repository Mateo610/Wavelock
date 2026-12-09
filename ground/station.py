"""Ground station core: every command goes input -> arbiter -> link, and every decision is logged."""

from __future__ import annotations

import json
import logging
import time
from pathlib import Path

from ground.arbiter import Arbiter, Command, Decision

log = logging.getLogger(__name__)


MANUAL_CONFIRM_S = 2.0   # time allowed for telemetry to show LOITER after we ask for it


class Station:
    def __init__(self, link, arbiter: Arbiter | None = None, log_path: str | Path = "logs/decisions.jsonl",
                 assisted_takeoff: bool = True):
        self.link = link
        self.arbiter = arbiter or Arbiter()
        self.assisted_takeoff = assisted_takeoff      # False on hardware until validated: pilot takes off
        if hasattr(link, "flow_quality_min"):
            link.flow_quality_min = self.arbiter.limits.flow_quality_min
        self.last_execution: tuple[bool, str] | None = None
        self.log_path = Path(log_path)
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.takeoff_xy: tuple[float, float] | None = None
        self.manual_active = False                    # gamepad has the sticks (LOITER)
        self.behaviors = None                         # ground.follow.BehaviorRunner (follow / goto_person)
        self._manual_confirmed = False
        self._manual_t0 = 0.0

    def submit(self, cmd: Command) -> Decision:
        state = self.link.snapshot()
        state.takeoff_xy = self.takeoff_xy
        decision = self.arbiter.evaluate(cmd, state)
        t_sent = None
        if decision.accepted and decision.sent:
            self._execute(decision.sent, state, cmd.source)
            t_sent = time.monotonic()
        self._log(decision, t_sent)
        level = logging.INFO if decision.accepted else logging.WARNING
        log.log(level, "%s %s -> %s", cmd.source, cmd.action, decision.reason)
        return decision

    # ------------------------------------------------------------ gamepad (pilot) controls
    def kill(self) -> None:
        """Motor kill: force-disarm NOW, in any mode, airborne or not. Bypasses the arbiter on purpose
        (it is the last-resort safety control) but is still logged."""
        self.link.disarm(force=True)
        self.manual_active = False
        self._stop_behaviors("kill")
        self.link.neutral_sticks()
        self._log_event("kill", "motor kill (force disarm)")
        log.warning("KILL: motors stopped")

    def manual_sticks(self, roll: int, pitch: int, throttle: int, yaw: int) -> bool:
        """Stream gamepad sticks while manual mode is active. Not arbitrated per-sample (20 Hz); the
        arbiter approved manual mode once, and we keep its priority lock so other sources stay out.
        Returns False (and does nothing) if manual mode isn't active or the drone left LOITER."""
        if not self.manual_active:
            return False
        state = self.link.snapshot()
        if state.mode == "LOITER":
            self._manual_confirmed = True
        waiting = not self._manual_confirmed and time.monotonic() - self._manual_t0 < MANUAL_CONFIRM_S
        if not state.armed or (state.mode != "LOITER" and not waiting):
            # something else took over (LAND from voice, GCS/EKF failsafe, disarm): give up the sticks
            self.manual_active = False
            self.link.neutral_sticks()
            self._log_event("manual_exit", f"left manual: mode={state.mode} armed={state.armed}")
            return False
        self.arbiter.refresh_lock("pilot_ui")
        self.link.rc_sticks(roll, pitch, throttle, yaw)
        return True

    def _stop_behaviors(self, reason: str) -> None:
        if self.behaviors is not None:
            self.behaviors.stop(reason)

    def _leave_manual(self) -> None:
        if self.manual_active:
            self.manual_active = False
            self.link.neutral_sticks()     # centre BEFORE the mode change so nothing inherits a deflection

    def _execute(self, sent: dict, state, source: str = "?") -> None:
        kind = sent["type"]
        link = self.link
        was_manual = self.manual_active
        if kind in ("land", "hold"):
            self._leave_manual()
            self._stop_behaviors(f"{kind} ({source})")
        if kind == "hold" and was_manual:
            # leaving manual: back to GUIDED and brake there. Only when leaving manual: a plain "hold"
            # never switches mode, so it can't cancel a failsafe LAND.
            link.set_mode("GUIDED")
        if kind == "arm_takeoff":
            if not self.assisted_takeoff:
                self.last_execution = (False, "pilot: take off in ALT_HOLD on the radio, then GUIDED")
                log.warning(self.last_execution[1])
                return
            ok, msg = link.takeoff_assisted(sent["alt"], sent.get("handover_alt", 0.5))
            self.last_execution = (ok, msg)
            (log.info if ok else log.error)("takeoff: %s", msg)
            if ok:
                s = link.snapshot()
                self.takeoff_xy = (s.x, s.y)          # session box is centered where we took off
        elif kind == "land":
            link.land()
        elif kind == "hold":
            link.hold()
        elif kind == "move_body":
            link.move_body(sent["dx"], sent["dy"], sent["dz"])
        elif kind == "yaw_relative":
            link.yaw_relative(sent["deg"])
        elif kind == "velocity_body":
            link.velocity_body(sent["vx"], sent["vy"], sent["vz"], sent["yaw_rate"])
        elif kind == "manual_on":
            self._stop_behaviors("pilot took manual control")
            link.neutral_sticks()          # centred first: LOITER must not inherit stale sticks
            link.set_mode("LOITER")
            self.manual_active = True
            self._manual_confirmed = False          # telemetry lags the mode switch a little
            self._manual_t0 = time.monotonic()
        elif kind == "behavior":
            if self.behaviors is None:
                self.last_execution = (False, "no camera/behaviour runner attached to this station")
            else:
                self.behaviors.start(sent["name"], sent.get("target"))
        else:
            raise ValueError(f"unknown instruction {kind}")

    def _log_event(self, action: str, reason: str) -> None:
        rec = {"t": time.time(), "source": "pilot_ui", "action": action, "accepted": True, "reason": reason}
        with self.log_path.open("a") as f:
            f.write(json.dumps(rec) + "\n")

    def _log(self, d: Decision, t_sent: float | None) -> None:
        rec = {
            "t": time.time(),
            "source": d.command.source,
            "action": d.command.action,
            "accepted": d.accepted,
            "reason": d.reason,
            "clamped": d.clamped,
            "sent": d.sent,
            "latency_input_to_sent_s": (t_sent - d.command.t_input) if t_sent else None,
            "command": d.command.model_dump(exclude={"t_input"}),
        }
        with self.log_path.open("a") as f:
            f.write(json.dumps(rec) + "\n")
