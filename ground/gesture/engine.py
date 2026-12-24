"""Turns a stream of per-frame hand poses into drone commands.

Vocabulary:
- Open palm held  -> take off
- Closed fist held -> motor kill
- 1-4 fingers up / down / left / right -> keep moving that way; finger count is the speed
- Both palms up, each holding 1-4 fingers -> keep moving forward.
  Finger count on each hand is that side's power: more left fingers yaw left while going forward.
- Both backs of the hands up, each holding 1-4 fingers -> same split, moving backward.
  Steer runs until the fingers go down.
- Index finger pointed up, traced in a circle -> the drone circles at its current altitude.
  One finger circle is one drone circle: the hand can stop, and the drone finishes the lap.

Rules:
- A gesture must be HELD (hold time per gesture) before it fires — no single-frame triggers.
- Takeoff and kill LATCH: drop the pose before they can fire again.
- Steer keeps sending velocity while the fingers stay up, and holds when they go down.
- A fist wins over any other pose in the same frame.
- Short tracking dropouts (< grace) don't reset a hold in progress.
- Command confidence = the worst per-frame pose confidence during the hold (the arbiter
  rejects gestures below its threshold, 0.8 by default).

Directions are in the PILOT's frame (mirrored camera). With the pilot standing BEHIND the drone
(default), pilot-right = drone-right. If the drone faces the pilot, set pilot_behind_drone=False.
"""

from __future__ import annotations

from dataclasses import dataclass

from ground.arbiter import Command

from .circle import CircleTracker, orbit_velocity
from .classifier import Hand, Pose, classify

HOLD_S = {
    "takeoff": 2.0,
    "kill": 1.0,
    "move": 0.8,
    "circle": 0.0,
}


@dataclass
class GestureEvent:
    t: float
    gesture: str                   # e.g. "move_right", "takeoff", "kill"
    command: Command | None        # None for kill (handled as station.kill) / ignored gestures
    note: str = ""


@dataclass
class EngineConfig:
    grace_s: float = 0.45
    lateral_step_m: float = 0.5
    vertical_step_m: float = 0.3
    max_step_m: float = 1.0
    max_speed_ms: float = 0.5
    pilot_behind_drone: bool = True

# Finger count -> fraction of max speed.
LEVEL_FRAC = {1: 0.25, 2: 0.50, 3: 0.75, 4: 1.00}
STEER_PERIOD_S = 0.07
YAW_PER_FINGER_DPS = 15.0   # one finger of left/right difference -> a slight turn
KILL_LOCKOUT_S = 1.8        # after a steer ends, a dropped hand often looks like a fist


class GestureEngine:
    def __init__(self, cfg: EngineConfig | None = None):
        self.cfg = cfg or EngineConfig()
        self._cand: str | None = None
        self._cand_since = 0.0
        self._cand_min_conf = 1.0
        self._last_seen = -1e9
        self._latched: str | None = None
        self.last_poses: list[Pose] = []
        self.circle = CircleTracker()
        self._circle_on = False
        self._last_circle_cmd = -1e9
        self._orbit_latched = False
        self._orbit_finished = False
        self._orbit_omega = 0.0
        self._orbit_turned = 0.0
        self._orbit_t = 0.0
        self._steering = False
        self._steer_label: str | None = None
        self._steer_conf = 1.0
        self._last_steer_cmd = -1e9
        self._last_hands: list[Hand] = []
        self._kill_lockout_until = -1e9
        self.armed = True

    # ------------------------------------------------------------------ status (for UI overlays)
    def in_command_mode(self, t: float) -> bool:
        return True

    @property
    def circle_busy(self) -> bool:
        return self._circle_on or self._orbit_latched

    @property
    def circle_omega(self) -> float:
        return self._orbit_omega or self.circle.omega

    def hold_progress(self, t: float) -> tuple[str | None, float]:
        if self._cand is None:
            return None, 0.0
        need = HOLD_S[self._kind(self._cand)]
        return self._cand, min(1.0, (t - self._cand_since) / need)

    # ------------------------------------------------------------------ main step
    def update(self, t: float, hands: list[Hand], armed: bool = True) -> list[GestureEvent]:
        self.armed = armed
        poses = [classify(h) for h in hands]
        self.last_poses = poses
        self._last_hands = hands
        label, conf = self._combine(hands, poses)
        if label == "kill" and t < self._kill_lockout_until:
            label, conf = None, 0.0
        if not armed:
            label, conf = self._ground_gate(label, conf)
            if self._circle_on or self._orbit_latched:
                self.circle.reset()
                self._circle_on = False
                self._orbit_latched = False
        circle_events = self._circle_step(t, hands, poses, label) if armed else []
        if circle_events or self._circle_on:
            self._steering = False
            return circle_events

        events: list[GestureEvent] = []
        if self._steering:
            still = label is not None and label.startswith("move_")
            if still:
                self._last_seen = t
                self._steer_label, self._steer_conf = label, conf
                self._cand = label
                return self._steer_tick(t)
            if label is None and t - self._last_seen <= self.cfg.grace_s:
                return self._steer_tick(t)
            events += self._stop_steer(t, "fingers down")

        if label is None:
            if self._cand is not None and t - self._last_seen > self.cfg.grace_s:
                self._cand = None
                self._latched = None
            return events
        self._last_seen = t
        if label != self._cand:
            self._cand, self._cand_since, self._cand_min_conf = label, t, conf
            if label != self._latched:
                self._latched = None
            return events
        self._cand_min_conf = min(self._cand_min_conf, conf)
        if t - self._cand_since < HOLD_S[self._kind(label)]:
            return events
        if label.startswith("move_"):
            self._steering = True
            self._steer_label, self._steer_conf = label, self._cand_min_conf
            return events + self._steer_tick(t)
        if label == self._latched:
            return events

        self._latched = label
        return events + [self._fire(t, label, self._cand_min_conf)]

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _kind(label: str) -> str:
        return "move" if label.startswith("move_") else label

    def _speed(self, level: int) -> float:
        return self.cfg.max_speed_ms * LEVEL_FRAC[level]

    def _steer_tick(self, t: float) -> list[GestureEvent]:
        if self._steer_label is None or t - self._last_steer_cmd < STEER_PERIOD_S:
            return []
        self._last_steer_cmd = t
        return [GestureEvent(t, self._steer_label, self._steer_command(self._steer_label, self._steer_conf))]

    def _stop_steer(self, t: float, note: str) -> list[GestureEvent]:
        self._steering = False
        self._steer_label = None
        self._cand = None
        self._kill_lockout_until = t + KILL_LOCKOUT_S
        return [GestureEvent(t, "steer_stop",
                             Command(source="gesture", action="hold", confirmed=True),
                             note)]

    def _index_tip(self, hands: list[Hand], poses: list[Pose]) -> tuple[float, float] | None:
        """Index fingertip while pointing. Start only on index-up; keep tracking if the finger tilts."""
        best = None
        for hand, pose in zip(hands, poses, strict=False):
            level = int(pose.detail.get("level", 0))
            pointing = pose.name in ("point", "steer") and (pose.name == "point" or level == 1)
            if not pointing or len(hand.landmarks) != 21:
                continue
            if pose.direction != "up" and not self._circle_on:
                continue
            if best is None or pose.confidence > best[0]:
                tip = hand.landmarks[8]
                best = (pose.confidence, tip[0], tip[1])
        if best is None:
            return None
        return best[1], best[2]

    def _stop_orbit(self, t: float, note: str) -> list[GestureEvent]:
        self.circle.reset()
        self._circle_on = False
        self._orbit_latched = False
        self._orbit_finished = False
        self._orbit_omega = 0.0
        self._orbit_turned = 0.0
        self._orbit_t = 0.0
        self._kill_lockout_until = t + KILL_LOCKOUT_S
        return [GestureEvent(t, "circle_stop",
                             Command(source="gesture", action="hold", confirmed=True),
                             note)]

    def _orbit_event(self, t: float) -> list[GestureEvent]:
        if t - self._last_circle_cmd < 0.07:
            return []
        dt = 0.0 if self._orbit_t <= 0.0 else max(0.0, t - self._orbit_t)
        self._orbit_t = t
        self._last_circle_cmd = t
        vx, vy, vz, yaw_rate = orbit_velocity(
            self._orbit_omega, 0.0, self.cfg.pilot_behind_drone, speed=self.cfg.max_speed_ms)
        self._orbit_turned += abs(yaw_rate) * dt
        if self._orbit_latched and self._orbit_turned >= 360.0:
            self._orbit_finished = True
            self.circle.reset()
            self._circle_on = False
            self._orbit_latched = False
            self._kill_lockout_until = t + KILL_LOCKOUT_S
            return [GestureEvent(t, "circle_stop",
                                 Command(source="gesture", action="hold", confirmed=True),
                                 "circle finished")]
        cmd = Command(source="gesture", action="velocity", vx=vx, vy=vy, vz=vz,
                      yaw_rate=yaw_rate, confidence=1.0, confirmed=True)
        note = "clockwise" if yaw_rate > 0 else "counterclockwise"
        return [GestureEvent(t, "circle", cmd, note)]

    @staticmethod
    def _one_finger_steer(poses: list[Pose]) -> bool:
        named = [p for p in poses if p.name != "none"]
        return (len(named) == 1 and named[0].name == "steer"
                and int(named[0].detail.get("level", 0)) == 1)

    def _circle_step(self, t: float, hands: list[Hand], poses: list[Pose],
                     label: str | None) -> list[GestureEvent]:
        # A fist, palm, two-hand forward/back, or 2-4 finger steer ends any circle.
        # One finger still owns the circle: index-up can climb if it never rotates.
        was_on = self._circle_on or self._orbit_latched
        if label is not None and not self._one_finger_steer(poses):
            if was_on:
                return self._stop_orbit(t, "circle stopped")
            self.circle.reset()
            self._circle_on = False
            return []
        circling = self.circle.update(t, self._index_tip(hands, poses))
        self._circle_on = circling
        if self._orbit_finished:
            if not circling:
                self._orbit_finished = False
                self._orbit_omega = 0.0
                self._orbit_turned = 0.0
                self._orbit_t = 0.0
            return []
        if circling and self.circle.omega:
            self._orbit_omega = self.circle.omega
        if circling and self.circle.lap:
            self._orbit_latched = True
        if circling or self._orbit_latched:
            if self._orbit_omega == 0.0:
                self._orbit_omega = 1.0
            return self._orbit_event(t)
        if was_on:
            return self._stop_orbit(t, "circle stopped")
        return []

    @staticmethod
    def _ground_gate(label: str | None, conf: float) -> tuple[str | None, float]:
        """On the ground, upward hands mean take off. Climb and descend wait until the drone is flying."""
        if label is None or label in ("kill", "takeoff"):
            return label, conf
        if label.startswith("move_up_") or label.startswith("move_forward_"):
            return "takeoff", conf
        if label.startswith("move_"):
            return None, 0.0
        return label, conf

    def _combine(self, hands: list[Hand], poses: list[Pose]) -> tuple[str | None, float]:
        named = [(h, p) for h, p in zip(hands, poses, strict=False) if p.name != "none"]
        fists = [p for _, p in named if p.name == "fist"]
        if fists:
            p = max(fists, key=lambda q: q.confidence)
            return "kill", p.confidence
        palms = [p for _, p in named if p.name == "open_palm"]
        if palms:
            p = max(palms, key=lambda q: q.confidence)
            return "takeoff", p.confidence
        ups = [(h, p) for h, p in named if p.name in ("steer", "point", "vsign")
               and p.direction == "up"]
        if len(ups) >= 2:
            left_h, left_p = min(ups, key=lambda hp: hp[0].landmarks[0][0])
            right_h, right_p = max(ups, key=lambda hp: hp[0].landmarks[0][0])
            left_n = int(left_p.detail.get("level", 1))
            right_n = int(right_p.detail.get("level", 1))
            conf = min(left_p.confidence, right_p.confidence)
            left_face = left_p.detail.get("facing", "palm")
            right_face = right_p.detail.get("facing", "palm")
            if left_face == "back" and right_face == "back":
                return f"move_back_{left_n}_{right_n}", conf
            if left_face != "back" and right_face != "back":
                return f"move_forward_{left_n}_{right_n}", conf
        steers = [p for _, p in named if p.name in ("steer", "point", "vsign")
                  and p.direction in ("up", "down", "left", "right")]
        if steers:
            p = max(steers, key=lambda q: q.confidence)
            level = int(p.detail.get("level", 2 if p.name == "vsign" else 1))
            return f"move_{p.direction}_{level}", p.confidence
        return None, 0.0

    def _fire(self, t: float, label: str, conf: float) -> GestureEvent:
        if label == "kill":
            return GestureEvent(t, "kill", None, "motor kill")
        return GestureEvent(t, label, self._command(label, conf))

    def _command(self, label: str, conf: float) -> Command:
        if label == "takeoff":
            return Command(source="gesture", action="arm_takeoff", confirmed=True,
                           confidence=conf)   # the 2 s hold is the confirmation
        if label.startswith("move_"):
            return self._steer_command(label, conf)
        raise ValueError(label)

    def _steer_command(self, label: str, conf: float) -> Command:
        c = self.cfg
        side = 1.0 if c.pilot_behind_drone else -1.0
        # The hold is the confirmation. Real finger poses often score ~0.3–0.4, below the
        # arbiter's 0.8 gesture gate, even when the direction is right.
        base = dict(source="gesture", confidence=conf, confirmed=True)
        parts = label.split("_")
        if len(parts) == 4 and parts[1] in ("forward", "back"):
            left_n, right_n = int(parts[2]), int(parts[3])
            speed = 0.5 * (self._speed(left_n) + self._speed(right_n))
            # More fingers on the left hand = more left-side power = yaw left.
            yaw = -(left_n - right_n) * YAW_PER_FINGER_DPS * side
            vx = speed if parts[1] == "forward" else -speed
            return Command(action="velocity", vx=vx, yaw_rate=yaw, **base)
        _, direction, level_s = parts
        speed = self._speed(int(level_s))
        vel = {
            "forward": dict(vx=speed),
            "left": dict(vy=-speed * side),
            "right": dict(vy=speed * side),
            "up": dict(vz=-speed),
            "down": dict(vz=speed),
        }
        if direction not in vel:
            raise ValueError(label)
        return Command(action="velocity", **vel[direction], **base)
