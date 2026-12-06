"""Pure stick math: deadzone/expo shaping, Mode-2 mapping to ArduPilot PWM, and a soft session box.

Stick values are in [-1, 1] as SDL reports them: X right = +1, Y DOWN = +1 (pushing a stick up gives -1).

Mode 2 (standard): left stick = throttle (up/down) + yaw (left/right); right stick = pitch + roll.
Manual flying uses LOITER, so with the default limits the sticks are *speed requests*:
  full right stick -> LOIT_SPEED_MS (0.5 m/s) * roll_pitch scale; centred -> brake and hold position.
  full left stick up -> PILOT_SPD_UP (0.5 m/s) * throttle scale; centred -> hold altitude.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class StickTuning:
    deadzone: float = 0.08     # PS sticks rest a few % off-centre; ignore that
    expo: float = 0.3          # 0 = linear, 1 = cubic: gentle near centre, full authority at the edge
    roll_pitch: float = 0.6    # fraction of full stick: 0.6 * 0.5 m/s = 0.3 m/s max indoors
    yaw: float = 0.25          # 0.25 * PILOT_Y_RATE (202.5 deg/s default) = ~50 deg/s
    throttle: float = 0.8


DEFAULT_TUNING = StickTuning()


def shape(v: float, deadzone: float, expo: float) -> float:
    """Deadzone (rescaled so output starts at 0) then expo. Output in [-1, 1]."""
    v = max(-1.0, min(1.0, v))
    a = abs(v)
    if a <= deadzone:
        return 0.0
    a = (a - deadzone) / (1.0 - deadzone)
    a = (1 - expo) * a + expo * a ** 3
    return math.copysign(a, v)


def sticks_to_pwm(lx: float, ly: float, rx: float, ry: float,
                  tune: StickTuning = DEFAULT_TUNING) -> tuple[int, int, int, int]:
    """Raw SDL axes -> (roll, pitch, throttle, yaw) PWM for ArduPilot RC1-RC4.

    ArduPilot conventions: roll right = high PWM; pitch FORWARD = LOW PWM; throttle up = high; yaw right =
    high. SDL Y is +down, so pushing the right stick up (ry = -1) gives low pitch PWM = forward. Correct.
    """
    def pwm(x: float, scale: float) -> int:
        return int(round(1500 + 500 * scale * shape(x, tune.deadzone, tune.expo)))

    return (pwm(rx, tune.roll_pitch), pwm(ry, tune.roll_pitch), pwm(-ly, tune.throttle), pwm(lx, tune.yaw))


def soft_box(roll: int, pitch: int, pos_ne: tuple[float, float], center_ne: tuple[float, float],
             yaw_deg: float, half_m: float) -> tuple[int, int]:
    """Stop the pilot pushing further OUT of the session box (ArduPilot has no XY fence without GPS).

    Inside the box: sticks pass through. Past an edge: the outward component of the requested motion is
    removed; moving back in (or along the edge) is still allowed. Works in any heading.
    """
    fwd = (1500 - pitch) / 500.0         # +1 = forward
    right = (roll - 1500) / 500.0        # +1 = right
    yaw = math.radians(yaw_deg)
    n = fwd * math.cos(yaw) - right * math.sin(yaw)
    e = fwd * math.sin(yaw) + right * math.cos(yaw)
    dn, de = pos_ne[0] - center_ne[0], pos_ne[1] - center_ne[1]
    if (dn > half_m and n > 0) or (dn < -half_m and n < 0):
        n = 0.0
    if (de > half_m and e > 0) or (de < -half_m and e < 0):
        e = 0.0
    fwd = n * math.cos(yaw) + e * math.sin(yaw)
    right = -n * math.sin(yaw) + e * math.cos(yaw)
    return int(round(1500 + 500 * right)), int(round(1500 - 500 * fwd))
