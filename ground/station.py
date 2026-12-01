"""Ground station core: every command goes input -> arbiter -> link, and every decision is logged."""

from __future__ import annotations

import json
import logging
import time
from pathlib import Path

from ground.arbiter import Arbiter, Command, Decision

log = logging.getLogger(__name__)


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

    def submit(self, cmd: Command) -> Decision:
        state = self.link.snapshot()
        state.takeoff_xy = self.takeoff_xy
        decision = self.arbiter.evaluate(cmd, state)
        t_sent = None
        if decision.accepted and decision.sent:
            self._execute(decision.sent, state)
            t_sent = time.monotonic()
        self._log(decision, t_sent)
        level = logging.INFO if decision.accepted else logging.WARNING
        log.log(level, "%s %s -> %s", cmd.source, cmd.action, decision.reason)
        return decision

    def _execute(self, sent: dict, state) -> None:
        kind = sent["type"]
        link = self.link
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
        elif kind == "behavior":
            pass  # follow / goto_person behaviors live in ground/follow (not built yet)
        else:
            raise ValueError(f"unknown instruction {kind}")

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
