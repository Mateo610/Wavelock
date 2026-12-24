"""Safety arbiter: the only path from any input module to the drone.

Checks run in a fixed order; the first failure rejects the command with a human-readable reason.
"Reduce risk" actions (abort, land, hold, stop_follow) skip the checks that could block them.
"""

from __future__ import annotations

import math
import time

from .models import Command, Decision, Limits, VehicleState

# Lower number = higher priority
PRIORITY = {"abort": 0, "pilot_ui": 1, "voice": 2, "mcp": 2, "gesture": 3, "follow": 4}

ALLOWED: dict[str, set[str]] = {
    "abort": {"abort"},
    "pilot_ui": {"arm_takeoff", "land", "hold", "move", "yaw", "velocity", "follow", "goto_person",
                 "orbit", "stop_follow", "abort", "manual"},
    "voice": {"arm_takeoff", "land", "hold", "move", "yaw", "follow", "goto_person", "orbit", "stop_follow",
              "abort"},
    "mcp": {"arm_takeoff", "land", "hold", "move", "yaw", "follow", "goto_person", "orbit", "stop_follow"},
    "gesture": {"arm_takeoff", "land", "hold", "move", "yaw", "velocity", "follow", "stop_follow"},
    "follow": {"velocity", "hold", "land"},          # land: only after losing the target and idling
}

SAFE_ACTIONS = {"abort", "land", "hold", "stop_follow"}          # never blocked by locks/flow/bounds
# arm_takeoff is NOT flow-gated: on the ground the rangefinder reads ~0 m and flow quality is low by
# design. Takeoff climbs in ALT_HOLD and only hands over to GUIDED once flow is healthy (see link).
NEEDS_FLOW = {"move", "yaw", "velocity", "follow", "goto_person", "orbit", "manual"}   # manual = LOITER
NEEDS_GUIDED_ARMED = {"move", "yaw", "velocity", "follow", "goto_person", "orbit"}


class Arbiter:
    def __init__(self, limits: Limits | None = None, clock=time.monotonic):
        self.limits = limits or Limits()
        self.clock = clock
        self._last_discrete: dict[str, float] = {}
        self._last_velocity_t: float = -1e9
        self._lock_source: str | None = None
        self._lock_until: float = -1e9

    # ------------------------------------------------------------------ public
    def evaluate(self, cmd: Command, state: VehicleState) -> Decision:
        now = self.clock()
        L = self.limits

        def reject(reason: str) -> Decision:
            return Decision(accepted=False, reason=reason, command=cmd)

        # 0. Abort always goes through (link layer will try to LAND even on a stale link)
        if cmd.action == "abort":
            self._take_lock(cmd.source, now)
            return Decision(accepted=True, reason="abort: land now", command=cmd, sent={"type": "land"})

        # 1. Link health
        if now - state.last_heartbeat_t > L.heartbeat_timeout_s:
            return reject("link: no vehicle heartbeat")

        # 2. Whitelist
        if cmd.action not in ALLOWED.get(cmd.source, set()):
            return reject(f"whitelist: {cmd.source} may not send {cmd.action}")

        # Safe actions: only need link + whitelist
        if cmd.action in SAFE_ACTIONS:
            if cmd.action == "land" and not state.armed:
                return reject("mode: already disarmed")
            self._take_lock(cmd.source, now)
            sent = {"type": "land"} if cmd.action == "land" else {"type": "hold"}
            return Decision(accepted=True, reason=f"{cmd.action}: ok", command=cmd, sent=sent)

        # 3. Mode / arming state
        if cmd.action == "arm_takeoff":
            if state.armed:
                return reject("mode: already armed")
            if not state.origin_set:
                return reject("mode: EKF origin not set")
            if not cmd.confirmed:
                return reject("confirm: arm/takeoff needs a confirmation step")
            if state.rangefinder_m is None:
                return reject("sensors: no rangefinder data")
            if state.prearm_ok is False:
                return reject("mode: pre-arm checks failing — drone not ready to arm")
        elif cmd.action == "manual":
            if not state.armed:
                return reject("mode: not armed — take off first")
            if state.alt < L.alt_min_m:
                return reject(f"mode: below {L.alt_min_m} m — take off first")
        elif cmd.action in NEEDS_GUIDED_ARMED:
            if not state.armed:
                return reject("mode: not armed")
            if state.mode != "GUIDED":
                return reject(f"mode: {state.mode} — switch to GUIDED for autonomous commands")

        # 4. Priority lock (a higher-priority source recently took control)
        if (self._lock_source is not None and now < self._lock_until
                and PRIORITY[cmd.source] > PRIORITY[self._lock_source]):
            return reject(f"priority: {self._lock_source} has control")

        # 5. Flow-quality gate
        if cmd.action in NEEDS_FLOW:
            if not state.rangefinder_ok:
                return reject("flow gate: rangefinder unhealthy — fly manually")
            if state.flow_quality < L.flow_quality_min:
                return reject("flow gate: optical flow quality low — fly manually")
            if state.flow_ok_since is None or now - state.flow_ok_since < L.flow_good_window_s:
                return reject("flow gate: optical flow not stable yet")

        # 6. Confidence
        need = L.min_confidence.get(cmd.source, 0.0)
        if cmd.confidence < need and not cmd.confirmed:
            return reject(f"confidence: {cmd.confidence:.2f} < {need:.2f} — confirm in the UI")

        # 7. Rate limit
        if cmd.action == "velocity":
            if now - self._last_velocity_t < 1.0 / L.velocity_max_hz:
                return reject("rate: velocity stream too fast")
        else:
            last = self._last_discrete.get(cmd.source, -1e9)
            if now - last < L.discrete_min_interval_s:
                return reject("rate: commands too close together")

        # 8. Bounds + session box (per action)
        handler = {
            "arm_takeoff": self._takeoff,
            "move": self._move,
            "yaw": self._yaw,
            "velocity": self._velocity,
            "follow": self._passthrough,
            "goto_person": self._passthrough,
            "orbit": self._passthrough,
            "manual": self._manual,
        }[cmd.action]
        decision = handler(cmd, state)
        if decision.accepted:
            if cmd.action == "velocity":
                self._last_velocity_t = now
            else:
                self._last_discrete[cmd.source] = now
            if cmd.action in ("follow", "goto_person", "orbit"):
                # The behaviour acts on the requester's behalf: hand it the lock, or the requester's own
                # lock would block the behaviour's first seconds. Higher-priority sources still preempt.
                self._take_lock("follow", now)
            elif PRIORITY[cmd.source] <= PRIORITY["voice"]:
                self._take_lock(cmd.source, now)
        return decision

    # ---------------------------------------------------------------- handlers
    def _manual(self, cmd: Command, state: VehicleState) -> Decision:
        """Gamepad takes the sticks: LOITER (centred stick = hold position, stick = speed request)."""
        return Decision(accepted=True, reason="manual: gamepad has the sticks (LOITER)", command=cmd,
                        sent={"type": "manual_on"})

    def _takeoff(self, cmd: Command, state: VehicleState) -> Decision:
        alt = self.limits.takeoff_alt_m
        return Decision(accepted=True, reason="arm_takeoff: ok", command=cmd,
                        sent={"type": "arm_takeoff", "alt": alt, "handover_alt": self.limits.handover_alt_m})

    def _move(self, cmd: Command, state: VehicleState) -> Decision:
        L = self.limits
        step = math.sqrt(cmd.dx ** 2 + cmd.dy ** 2 + cmd.dz ** 2)
        if step == 0:
            return Decision(accepted=False, reason="bounds: zero-length move", command=cmd)
        if step > L.max_step_m + 1e-9:
            return Decision(accepted=False, reason=f"bounds: step {step:.2f} m > {L.max_step_m} m",
                            command=cmd)
        new_alt = state.alt - cmd.dz
        if not (L.alt_min_m - 1e-9 <= new_alt <= L.alt_max_m + 1e-9):
            return Decision(accepted=False,
                            reason=f"bounds: altitude {new_alt:.2f} m outside {L.alt_min_m}-{L.alt_max_m} m",
                            command=cmd)
        dx, dy, clamped = self._clamp_move_to_box(state, cmd.dx, cmd.dy)
        if math.sqrt(dx ** 2 + dy ** 2 + cmd.dz ** 2) < 1e-3:
            return Decision(accepted=False, reason="box: already at the safety box edge", command=cmd)
        reason = "move: clamped to safety box" if clamped else "move: ok"
        return Decision(accepted=True, reason=reason, command=cmd, clamped=clamped,
                        sent={"type": "move_body", "dx": dx, "dy": dy, "dz": cmd.dz})

    def _yaw(self, cmd: Command, state: VehicleState) -> Decision:
        if abs(cmd.yaw_deg) > self.limits.max_yaw_step_deg:
            return Decision(accepted=False, reason="bounds: yaw step too large", command=cmd)
        if cmd.yaw_deg == 0:
            return Decision(accepted=False, reason="bounds: zero yaw", command=cmd)
        return Decision(accepted=True, reason="yaw: ok", command=cmd,
                        sent={"type": "yaw_relative", "deg": cmd.yaw_deg})

    def _velocity(self, cmd: Command, state: VehicleState) -> Decision:
        """Velocity is clamped (not rejected) so follow mode degrades smoothly."""
        L = self.limits
        clamped = False
        vx, vy, vz, yr = cmd.vx, cmd.vy, cmd.vz, cmd.yaw_rate
        speed = math.sqrt(vx ** 2 + vy ** 2 + vz ** 2)
        if speed > L.max_speed_ms:
            k = L.max_speed_ms / speed
            vx, vy, vz = vx * k, vy * k, vz * k
            clamped = True
        if abs(yr) > L.max_yaw_rate_dps:
            yr = math.copysign(L.max_yaw_rate_dps, yr)
            clamped = True
        # altitude envelope: block vertical motion that leaves it
        future_alt = state.alt - vz * L.velocity_lookahead_s
        if not (L.alt_min_m <= future_alt <= L.alt_max_m):
            vz, clamped = 0.0, True
        # session box: zero horizontal motion that would leave it
        nx, ny = self._predict_xy(state, vx * L.velocity_lookahead_s, vy * L.velocity_lookahead_s)
        if not self._in_box(state, nx, ny):
            vx, vy, clamped = 0.0, 0.0, True
        reason = "velocity: clamped to limits" if clamped else "velocity: ok"
        return Decision(accepted=True, reason=reason, command=cmd, clamped=clamped,
                        sent={"type": "velocity_body", "vx": vx, "vy": vy, "vz": vz, "yaw_rate": yr})

    def _passthrough(self, cmd: Command, state: VehicleState) -> Decision:
        """follow / goto_person start a ground-side behavior; its velocity output is arbitrated separately."""
        if cmd.action == "goto_person" and not cmd.target:
            return Decision(accepted=False, reason="goto_person: no target name", command=cmd)
        sent = {"type": "behavior", "name": cmd.action, "target": cmd.target}
        if cmd.action == "orbit":
            sent["direction"] = -1 if cmd.dy < 0 else 1
        return Decision(accepted=True, reason=f"{cmd.action}: started", command=cmd, sent=sent)

    # ----------------------------------------------------------------- helpers
    def _predict_xy(self, state: VehicleState, dx: float, dy: float) -> tuple[float, float]:
        """Body (fwd, right) offset -> local NED (north, east)."""
        yaw = math.radians(state.yaw_deg)
        n = state.x + dx * math.cos(yaw) - dy * math.sin(yaw)
        e = state.y + dx * math.sin(yaw) + dy * math.cos(yaw)
        return n, e

    def _in_box(self, state: VehicleState, n: float, e: float) -> bool:
        cx, cy = state.takeoff_xy if state.takeoff_xy is not None else (state.x, state.y)
        h = self.limits.box_half_xy_m + 1e-9
        return abs(n - cx) <= h and abs(e - cy) <= h

    def _clamp_move_to_box(self, state: VehicleState, dx: float, dy: float) -> tuple[float, float, bool]:
        """Keep a body-frame step inside the session box instead of refusing the whole steer."""
        nx, ny = self._predict_xy(state, dx, dy)
        if self._in_box(state, nx, ny):
            return dx, dy, False
        cx, cy = state.takeoff_xy if state.takeoff_xy is not None else (state.x, state.y)
        h = self.limits.box_half_xy_m
        nx = min(max(nx, cx - h), cx + h)
        ny = min(max(ny, cy - h), cy + h)
        dn, de = nx - state.x, ny - state.y
        yaw = math.radians(state.yaw_deg)
        dx_c = dn * math.cos(yaw) + de * math.sin(yaw)
        dy_c = -dn * math.sin(yaw) + de * math.cos(yaw)
        return dx_c, dy_c, True

    def lock_status(self) -> tuple[str | None, float]:
        """(source holding the priority lock, seconds left), or (None, 0) — for the dashboard."""
        left = self._lock_until - self.clock()
        return (self._lock_source, left) if self._lock_source and left > 0 else (None, 0.0)

    def refresh_lock(self, source: str) -> None:
        """Keep the priority lock while a continuous source (gamepad sticks) stays in control."""
        self._take_lock(source, self.clock())

    def _take_lock(self, source: str, now: float) -> None:
        self._lock_source = source
        self._lock_until = now + self.limits.preempt_s
