"""Turns a stream of per-frame hand poses into drone commands.

Rules:
- A gesture must be HELD (hold time per gesture) before it fires — no single-frame triggers.
- After firing, a gesture is LATCHED: drop it (or change it) before it can fire again.
- Most commands need COMMAND MODE: both palms open for 1.5 s ("I'm talking to the drone").
  Command mode stays on while recognized hand poses are visible and ends 15 s after the last one
  (so it survives a takeoff). HOLD (one open palm) and LAND (fist) work anytime.
- Short tracking dropouts (< grace) don't reset a hold in progress.
- Command confidence = the worst per-frame pose confidence during the hold (the arbiter
  rejects gestures below its threshold, 0.8 by default).

Directions are in the PILOT's frame (mirrored camera). With the pilot standing BEHIND the drone
(default), pilot-right = drone-right. If the drone faces the pilot, set pilot_behind_drone=False.
"""

from __future__ import annotations

from dataclasses import dataclass

from ground.arbiter import Command

from .classifier import Hand, Pose, classify

HOLD_S = {
    "enter_command_mode": 1.5,
    "takeoff": 2.0,
    "land": 1.0,
    "hold": 0.6,
    "move": 0.8,
    "yaw": 0.8,
}
NO_MODE_NEEDED = {"land", "hold", "enter_command_mode"}


@dataclass
class GestureEvent:
    t: float
    gesture: str                   # e.g. "move_right", "takeoff", "enter_command_mode"
    command: Command | None        # None for mode changes / ignored gestures
    note: str = ""


@dataclass
class EngineConfig:
    command_mode_s: float = 15.0
    grace_s: float = 0.25
    lateral_step_m: float = 0.5
    vertical_step_m: float = 0.3
    forward_step_m: float = 0.5
    yaw_step_deg: float = 45.0
    pilot_behind_drone: bool = True


class GestureEngine:
    def __init__(self, cfg: EngineConfig | None = None):
        self.cfg = cfg or EngineConfig()
        self.command_mode_until = -1e9
        self._cand: str | None = None
        self._cand_since = 0.0
        self._cand_min_conf = 1.0
        self._last_seen = -1e9
        self._latched: str | None = None
        self.last_poses: list[Pose] = []

    # ------------------------------------------------------------------ status (for UI overlays)
    def in_command_mode(self, t: float) -> bool:
        return t < self.command_mode_until

    def hold_progress(self, t: float) -> tuple[str | None, float]:
        if self._cand is None:
            return None, 0.0
        need = HOLD_S[self._kind(self._cand)]
        return self._cand, min(1.0, (t - self._cand_since) / need)

    # ------------------------------------------------------------------ main step
    def update(self, t: float, hands: list[Hand]) -> list[GestureEvent]:
        poses = [classify(h) for h in hands]
        self.last_poses = poses
        label, conf = self._combine(poses)

        if label is None:
            if self._cand is not None and t - self._last_seen > self.cfg.grace_s:
                self._cand = None
                self._latched = None
            return []
        self._last_seen = t
        if self.in_command_mode(t):                      # actively gesturing keeps the drone listening
            self.command_mode_until = max(self.command_mode_until, t + self.cfg.command_mode_s)
        if label != self._cand:
            self._cand, self._cand_since, self._cand_min_conf = label, t, conf
            if label != self._latched:
                self._latched = None
            return []
        self._cand_min_conf = min(self._cand_min_conf, conf)
        if label == self._latched or t - self._cand_since < HOLD_S[self._kind(label)]:
            return []

        self._latched = label
        return [self._fire(t, label, self._cand_min_conf)]

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _kind(label: str) -> str:
        return label.split("_")[0] if label.split("_")[0] in ("move", "yaw") else label

    def _combine(self, poses: list[Pose]) -> tuple[str | None, float]:
        named = [p for p in poses if p.name != "none"]
        if len(named) >= 2:
            a, b = named[0], named[1]
            if a.name == b.name == "open_palm":
                return "enter_command_mode", min(a.confidence, b.confidence)
            if a.name == b.name == "thumb" and a.direction == b.direction == "up":
                return "takeoff", min(a.confidence, b.confidence)
        if not named:
            return None, 0.0
        p = max(named, key=lambda q: q.confidence)
        if p.name == "open_palm":
            return "hold", p.confidence
        if p.name == "fist":
            return "land", p.confidence
        if p.name == "point":
            return f"move_{p.direction}", p.confidence
        if p.name == "vsign" and p.direction in ("up", "down"):
            return ("move_forward" if p.direction == "up" else "move_back"), p.confidence
        if p.name == "thumb" and p.direction in ("left", "right"):
            return f"yaw_{p.direction}", p.confidence
        return None, 0.0

    def _fire(self, t: float, label: str, conf: float) -> GestureEvent:
        kind = self._kind(label)
        if kind not in NO_MODE_NEEDED and not self.in_command_mode(t):
            return GestureEvent(t, label, None, "ignored: not in command mode (hold both palms open)")
        if label == "enter_command_mode":
            self.command_mode_until = t + self.cfg.command_mode_s
            return GestureEvent(t, label, None, "command mode on")
        if kind not in NO_MODE_NEEDED:
            self.command_mode_until = t + self.cfg.command_mode_s
        return GestureEvent(t, label, self._command(label, conf))

    def _command(self, label: str, conf: float) -> Command:
        c = self.cfg
        side = 1.0 if c.pilot_behind_drone else -1.0          # pilot-right -> drone-right when behind it
        base = dict(source="gesture", confidence=conf)
        if label == "takeoff":
            return Command(action="arm_takeoff", confirmed=True, **base)   # the 2 s hold is the confirmation
        if label == "land":
            return Command(action="land", **base)
        if label == "hold":
            return Command(action="hold", **base)
        moves = {
            "move_left": dict(dy=-c.lateral_step_m * side),
            "move_right": dict(dy=c.lateral_step_m * side),
            "move_up": dict(dz=-c.vertical_step_m),
            "move_down": dict(dz=c.vertical_step_m),
            "move_forward": dict(dx=c.forward_step_m * side),
            "move_back": dict(dx=-c.forward_step_m * side),
        }
        if label in moves:
            return Command(action="move", **moves[label], **base)
        if label in ("yaw_left", "yaw_right"):
            deg = c.yaw_step_deg if label == "yaw_right" else -c.yaw_step_deg
            return Command(action="yaw", yaw_deg=deg * side, **base)
        raise ValueError(label)
