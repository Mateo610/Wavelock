"""Ground station core: every command goes input -> arbiter -> link, and every decision is logged.

Thread-safe: in the single ground process (ground.app) the gamepad, voice, gestures, MCP, the dashboard and
the follow loop all submit from their own threads. One lock covers "arbiter decides -> link sends", so two
sources can't interleave between a check and its action. Anything slow runs AFTER the lock is released:
the assisted takeoff (~10-20 s) and waiting for a behaviour thread to finish. So a land/abort/kill is never
stuck behind a takeoff, and land/abort/kill CANCEL a takeoff in progress.
"""

from __future__ import annotations

import json
import logging
import threading
import time
from collections import deque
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
        self._lock = threading.RLock()
        self._takeoff_cancel: threading.Event | None = None    # set = abandon the takeoff in progress
        self._stop_gen = 0                                     # bumps whenever behaviours are stopped
        self.recent: deque[dict] = deque(maxlen=50)            # last decisions/events, for the dashboard
        self.last_command_t = 0.0                              # last accepted command from a person
        self._file_lock = threading.Lock()                     # decisions + telemetry share one log

    @property
    def taking_off(self) -> bool:
        ev = self._takeoff_cancel
        return ev is not None and not ev.is_set()

    def submit(self, cmd: Command, wait: bool = True) -> Decision:
        """Arbitrate and execute. wait=False returns as soon as the arbiter has decided and the command is
        sent; slow follow-up work (the assisted takeoff) then runs on its own thread, so the caller (a
        voice or web request) stays free to send land/abort."""
        after: list = []
        with self._lock:
            runner = self.behaviors
            if (cmd.source == "follow" and cmd.action == "velocity" and runner is not None
                    and runner.stopping):
                # the behaviour was told to stop while this command was on its way: drop it
                return Decision(accepted=False, reason="follow: behaviour stopping", command=cmd)
            state = self.link.snapshot()
            state.takeoff_xy = self.takeoff_xy
            decision = self.arbiter.evaluate(cmd, state)
            if decision.accepted and cmd.source != "follow":
                self.last_command_t = time.monotonic()
            t_sent = None
            if decision.accepted and decision.sent:
                after = self._execute(decision.sent, state, cmd.source)
                t_sent = time.monotonic()
            self._log(decision, t_sent)
        level = logging.INFO if decision.accepted else logging.WARNING
        log.log(level, "%s %s -> %s", cmd.source, cmd.action, decision.reason)
        if after:                                              # slow work, lock released
            def run_after():
                for fn in after:
                    fn()
            if wait:
                run_after()
            else:
                threading.Thread(target=run_after, daemon=True, name=f"wavelock-{cmd.action}").start()
        return decision

    # ------------------------------------------------------------ gamepad (pilot) controls
    def kill(self) -> None:
        """Motor kill: force-disarm NOW, in any mode, airborne or not. Bypasses the arbiter on purpose
        (it is the last-resort safety control) but is still logged."""
        self.link.disarm(force=True)                # first, before any lock: nothing may delay this
        self._cancel_takeoff()
        self.manual_active = False
        join = self._signal_stop_behaviors("kill")
        self.link.neutral_sticks()
        self._log_event("kill", "motor kill (force disarm)")
        log.warning("KILL: motors stopped")
        join()

    def manual_sticks(self, roll: int, pitch: int, throttle: int, yaw: int) -> bool:
        """Stream gamepad sticks while manual mode is active. Not arbitrated per-sample (20 Hz); the
        arbiter approved manual mode once, and we keep its priority lock so other sources stay out.
        Returns False (and does nothing) if manual mode isn't active or the drone left LOITER."""
        with self._lock:
            return self._manual_sticks(roll, pitch, throttle, yaw)

    def _manual_sticks(self, roll: int, pitch: int, throttle: int, yaw: int) -> bool:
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

    def _signal_stop_behaviors(self, reason: str):
        """Tell the behaviour to stop now (non-blocking) and return a function that waits for it to end.
        The wait happens outside the lock: the behaviour thread may itself be waiting for the lock."""
        self._stop_gen += 1
        runner = self.behaviors
        if runner is None or not runner.active:
            return lambda: None
        runner.request_stop()
        return lambda: runner.stop(reason)

    def _cancel_takeoff(self) -> None:
        if self._takeoff_cancel is not None:
            self._takeoff_cancel.set()

    def _run_takeoff(self, sent: dict, cancel: threading.Event) -> None:
        try:
            ok, msg = self.link.takeoff_assisted(sent["alt"], sent.get("handover_alt", 0.5), cancel=cancel)
        finally:
            with self._lock:
                if self._takeoff_cancel is cancel:
                    self._takeoff_cancel = None
        self.last_execution = (ok, msg)
        (log.info if ok else log.error)("takeoff: %s", msg)
        if ok:
            s = self.link.snapshot()
            self.takeoff_xy = (s.x, s.y)          # session box is centered where we took off

    def _start_behavior(self, name: str, target: str | None, gen: int, direction: int = 1) -> None:
        self.behaviors.stop("replaced by a new behaviour")      # waits for the old one, outside the lock
        with self._lock:
            if gen != self._stop_gen:                            # a land/hold/kill came in meanwhile
                self.last_execution = (False, f"{name} not started: cancelled by a newer command")
                return
            if name == "orbit":
                self.behaviors.start(name, target, direction=direction)
            else:
                self.behaviors.start(name, target)

    def _leave_manual(self) -> None:
        if self.manual_active:
            self.manual_active = False
            self.link.neutral_sticks()     # centre BEFORE the mode change so nothing inherits a deflection

    def _execute(self, sent: dict, state, source: str = "?") -> list:
        """Send an accepted instruction. Called with the lock held; returns slow follow-up work to run
        after it is released."""
        kind = sent["type"]
        link = self.link
        after: list = []
        was_manual = self.manual_active
        if kind == "land":
            self._cancel_takeoff()
        if kind in ("land", "hold"):
            self._leave_manual()
            after.append(self._signal_stop_behaviors(f"{kind} ({source})"))
        if kind == "hold" and was_manual:
            # leaving manual: back to GUIDED and brake there. Only when leaving manual: a plain "hold"
            # never switches mode, so it can't cancel a failsafe LAND.
            link.set_mode("GUIDED")
        if kind == "arm_takeoff":
            if not self.assisted_takeoff:
                self.last_execution = (False, "pilot: take off in ALT_HOLD on the radio, then GUIDED")
                log.warning(self.last_execution[1])
                return after
            if self.taking_off:
                self.last_execution = (False, "takeoff already in progress")
                return after
            cancel = threading.Event()
            self._takeoff_cancel = cancel
            after.append(lambda: self._run_takeoff(sent, cancel))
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
            after.append(self._signal_stop_behaviors("pilot took manual control"))
            link.neutral_sticks()          # centred first: LOITER must not inherit stale sticks
            link.set_mode("LOITER")
            self.manual_active = True
            self._manual_confirmed = False          # telemetry lags the mode switch a little
            self._manual_t0 = time.monotonic()
        elif kind == "behavior":
            if self.behaviors is None:
                self.last_execution = (False, "no camera/behaviour runner attached to this station")
            else:
                gen = self._stop_gen
                after.append(lambda: self._start_behavior(sent["name"], sent.get("target"), gen,
                                                          sent.get("direction", 1)))
        else:
            raise ValueError(f"unknown instruction {kind}")
        return after

    def _log_event(self, action: str, reason: str) -> None:
        rec = {"t": time.time(), "source": "pilot_ui", "action": action, "accepted": True, "reason": reason}
        self.recent.append(rec)
        self.log_record(rec)

    def log_record(self, rec: dict) -> None:
        """Append one JSON line to the session log (decisions, events, telemetry; see ground.logview)."""
        line = json.dumps(rec) + "\n"
        with self._file_lock, self.log_path.open("a") as f:
            f.write(line)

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
        if not (d.command.action == "velocity" and d.accepted):    # 10 Hz follow stream: keep it off the UI
            self.recent.append({k: rec[k] for k in ("t", "source", "action", "accepted", "reason")})
        self.log_record(rec)
