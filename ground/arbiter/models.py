"""Message contract shared by every input module (gesture, voice, MCP, follow, UI) and the arbiter."""

from __future__ import annotations

import time
from typing import Literal

from pydantic import BaseModel, Field

Source = Literal["abort", "pilot_ui", "voice", "mcp", "gesture", "follow"]
Action = Literal[
    "arm_takeoff", "land", "hold", "move", "yaw", "velocity",
    "follow", "goto_person", "orbit", "stop_follow", "abort",
    "manual",   # pilot_ui only: gamepad takes the sticks (LOITER)
]


class Command(BaseModel):
    """A request from one input module. Body frame: dx forward, dy right, dz down (meters)."""

    source: Source
    action: Action
    dx: float = 0.0
    dy: float = 0.0
    dz: float = 0.0
    yaw_deg: float = 0.0          # relative yaw for action="yaw" (+ = clockwise seen from above)
    vx: float = 0.0               # body-frame velocity for action="velocity" (m/s)
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0         # deg/s
    target: str | None = None     # person name / track id
    # orbit: dy sign = which way to slide (+ = right, - = left)
    confidence: float = 1.0
    confirmed: bool = False       # second confirmation (gesture hold / UI click) for arm_takeoff etc.
    t_input: float = Field(default_factory=time.monotonic)   # when the human acted (latency metrics)


class VehicleState(BaseModel):
    """Snapshot of what the ground knows about the drone. Local frame is NED (z down) from the EKF origin."""

    last_heartbeat_t: float = 0.0   # monotonic time of last vehicle heartbeat
    mode: str = "UNKNOWN"
    armed: bool = False
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0                  # NED: negative = above origin
    yaw_deg: float = 0.0
    flow_quality: int = 0           # 0..255 from OPTICAL_FLOW
    flow_ok_since: float | None = None      # monotonic time flow has been continuously good
    rangefinder_m: float | None = None
    rangefinder_ok: bool = False
    origin_set: bool = False
    prearm_ok: bool | None = None   # from SYS_STATUS pre-arm health bit; None = unknown
    takeoff_xy: tuple[float, float] | None = None   # session-box center (set at takeoff)
    battery_v: float | None = None  # pack voltage (display only; ArduPilot's battery failsafe acts on it)
    battery_pct: int | None = None

    @property
    def alt(self) -> float:
        """Height above ground: rangefinder if healthy, else -z."""
        if self.rangefinder_ok and self.rangefinder_m is not None:
            return self.rangefinder_m
        return -self.z


class Limits(BaseModel):
    """Indoor safety envelope. Every number here is enforced by the arbiter."""

    heartbeat_timeout_s: float = 1.0
    max_step_m: float = 1.0
    max_speed_ms: float = 0.5
    max_yaw_rate_dps: float = 60.0
    max_yaw_step_deg: float = 180.0
    alt_min_m: float = 0.4
    alt_max_m: float = 2.0
    takeoff_alt_m: float = 1.0
    handover_alt_m: float = 0.5         # ALT_HOLD climb -> GUIDED handover height
    box_half_xy_m: float = 2.0
    discrete_min_interval_s: float = 0.5
    velocity_max_hz: float = 20.0
    velocity_lookahead_s: float = 0.5
    flow_quality_min: int = 50          # SITL reports ~51 in flight; tune on the real MTF-01 (task 8.4)
    flow_good_window_s: float = 1.0
    preempt_s: float = 2.0
    min_confidence: dict[str, float] = Field(
        default_factory=lambda: {"gesture": 0.8, "voice": 0.7, "mcp": 0.0, "follow": 0.6, "pilot_ui": 0.0}
    )


class Decision(BaseModel):
    accepted: bool
    reason: str
    command: Command
    sent: dict | None = None      # normalized instruction for the link layer
    clamped: bool = False
