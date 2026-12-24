"""Follow an index fingertip as it traces a circle, and turn that into a drone orbit.

The fingertip path is watched in the mirrored camera image. As soon as the finger starts
turning, the drone flies the same way at its current altitude. One complete finger circle
latches one full drone circle, so the hand can stop while the drone finishes. The orbit
runs at the arbiter speed and yaw-rate limits.
"""

from __future__ import annotations

import math
from collections import deque

# Normalized image units. A small wobble is not a circle.
MIN_SPEED = 0.045          # tip speed below this is a hover, not a circle
WINDOW_S = 0.12            # velocity baseline; short enough to follow the finger live
START_OMEGA = 0.9          # rad/s; begin following as soon as the tip is clearly turning
KEEP_OMEGA = 0.40          # keep following while the finger is still turning
GRACE_S = 0.22             # brief tracking dropouts do not stop the orbit
SMOOTH = 0.50              # blend new omega into the live estimate
MIN_TURN_DEG = 16.0        # ignore a twitch; a real turn passes this almost immediately
LAP_DEG = 320.0            # one finger circle, with a little slack for a real hand
ORBIT_SPEED = 0.50         # m/s, arbiter max_speed_ms
ORBIT_YAW_DPS = 60.0       # deg/s, arbiter max_yaw_rate_dps


def _unwrap_delta(a: float, b: float) -> float:
    d = b - a
    while d > math.pi:
        d -= 2 * math.pi
    while d < -math.pi:
        d += 2 * math.pi
    return d


class CircleTracker:
    def __init__(self):
        self.pts: deque[tuple[float, float, float]] = deque()
        self.active = False
        self.omega = 0.0          # rad/s, + = clockwise on screen
        self.radius = 0.0         # finger circle radius, normalized image units
        self._last_tip_t = -1e9
        self._heading: float | None = None
        self._heading_t = 0.0
        self._turned = 0.0
        self.lap = False          # True once the finger has completed one circle

    def reset(self) -> None:
        self.pts.clear()
        self.active = False
        self.omega = 0.0
        self.radius = 0.0
        self._last_tip_t = -1e9
        self._heading = None
        self._heading_t = 0.0
        self._turned = 0.0
        self.lap = False

    def update(self, t: float, tip: tuple[float, float] | None) -> bool:
        """Feed the index fingertip, or None when the point pose is gone. True while circling."""
        if tip is None:
            if self.active and t - self._last_tip_t <= GRACE_S:
                return True
            self.reset()
            return False
        self._last_tip_t = t
        self.pts.append((t, tip[0], tip[1]))
        while self.pts and t - self.pts[0][0] > WINDOW_S:
            self.pts.popleft()
        sample = self._measure(t)
        if sample is None:
            if self.active and abs(self.omega) >= KEEP_OMEGA:
                return True
            if not self.active:
                self._turned = 0.0
            return self.active
        omega, radius = sample
        turning = abs(omega) >= (KEEP_OMEGA if self.active else START_OMEGA)
        turned_enough = abs(self._turned) >= math.radians(MIN_TURN_DEG)
        if not (turning and turned_enough):
            if self.active and abs(omega) >= KEEP_OMEGA:
                self.omega = (1.0 - SMOOTH) * self.omega + SMOOTH * omega
                self.radius = radius
                return True
            if not self.active:
                return False
            self.active = False
            return False
        if self.active:
            self.omega = (1.0 - SMOOTH) * self.omega + SMOOTH * omega
        else:
            self.omega = omega
        self.active = True
        self.radius = radius
        return True

    def _measure(self, t: float) -> tuple[float, float] | None:
        if len(self.pts) < 2:
            return None
        t0, x0, y0 = self.pts[0]
        t1, x1, y1 = self.pts[-1]
        dt = t1 - t0
        if dt < 0.04:
            return None
        vx, vy = (x1 - x0) / dt, (y1 - y0) / dt
        speed = math.hypot(vx, vy)
        if speed < MIN_SPEED:
            return None
        heading = math.atan2(vy, vx)          # image y down; + heading change = clockwise on screen
        if self._heading is None:
            self._heading = heading
            self._heading_t = t
            return None
        dh = _unwrap_delta(self._heading, heading)
        hdt = max(t - self._heading_t, 1e-3)
        self._heading = heading
        self._heading_t = t
        omega = dh / hdt
        if self._turned == 0.0 or self._turned * dh >= 0:
            self._turned += dh
        else:
            self._turned = dh
        if abs(self._turned) >= math.radians(LAP_DEG):
            self.lap = True
        radius = speed / max(abs(omega), 0.4)
        return omega, radius


def orbit_velocity(omega: float, finger_radius: float = 0.0, pilot_behind_drone: bool = True,
                   speed: float = ORBIT_SPEED
                   ) -> tuple[float, float, float, float]:
    """Body-frame vx, vy, vz, yaw_rate for a level circle matching the finger direction.

    omega > 0 is clockwise on the pilot's screen. vz stays 0 so altitude holds.
    Speed and yaw rate sit on the arbiter limits so the circle is as fast as the indoor envelope allows.
    """
    del finger_radius
    side = 1.0 if pilot_behind_drone else -1.0
    sign = math.copysign(1.0, omega) * side
    return speed, 0.0, 0.0, sign * ORBIT_YAW_DPS
