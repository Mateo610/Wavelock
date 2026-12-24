"""MAVLink link to ArduPilot — the same code talks to SITL and to the real drone.

Only the connection string changes:
    SITL:        "udpin:0.0.0.0:14550"  (or "tcp:127.0.0.1:5760")
    Real drone:  "udpin:0.0.0.0:14550"  via the RadioMaster Pocket's ELRS backpack Wi-Fi
"""

from __future__ import annotations

import logging
import math
import threading
import time

from pymavlink import mavutil

from ground.arbiter.models import VehicleState

log = logging.getLogger(__name__)
M = mavutil.mavlink

# SET_POSITION_TARGET_LOCAL_NED type masks (bit set = field ignored)
MASK_POSITION_ONLY = (
    M.POSITION_TARGET_TYPEMASK_VX_IGNORE | M.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | M.POSITION_TARGET_TYPEMASK_VZ_IGNORE | M.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | M.POSITION_TARGET_TYPEMASK_AY_IGNORE | M.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | M.POSITION_TARGET_TYPEMASK_YAW_IGNORE | M.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)
MASK_VELOCITY_YAWRATE = (
    M.POSITION_TARGET_TYPEMASK_X_IGNORE | M.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | M.POSITION_TARGET_TYPEMASK_Z_IGNORE | M.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | M.POSITION_TARGET_TYPEMASK_AY_IGNORE | M.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | M.POSITION_TARGET_TYPEMASK_YAW_IGNORE
)

STREAMS_HZ = {
    M.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 10,
    M.MAVLINK_MSG_ID_ATTITUDE: 10,
    M.MAVLINK_MSG_ID_OPTICAL_FLOW: 10,
    M.MAVLINK_MSG_ID_DISTANCE_SENSOR: 10,
    M.MAVLINK_MSG_ID_SYS_STATUS: 2,
}


NEUTRAL_STICKS: tuple[int, int, int, int] = (1500, 1500, 1500, 1500)


class MavLink:
    def __init__(self, url: str, flow_quality_min: int = 50, rangefinder_range=(0.05, 8.0),
                 origin_latlon=(40.0, -75.0)):
        self.url = url
        self.flow_quality_min = flow_quality_min
        self.rf_min, self.rf_max = rangefinder_range
        self.origin_latlon = origin_latlon      # dummy origin; any valid non-zero location works indoors
        self.state = VehicleState()
        self._lock = threading.Lock()           # guards self.state
        self._send_lock = threading.Lock()
        self._stop = threading.Event()          # stops the GCS heartbeat (and everything on close)
        self._closed = threading.Event()        # stops the receive loop
        self._dead = threading.Event()          # TCP peer closed; pymavlink would otherwise spin on EOF
        self.conn = None
        self.statustext: list[str] = []
        # Stick values we keep re-sending (no RC receiver: see rc_sticks). Neutral = centred.
        self._sticks: tuple[int, int, int, int] = NEUTRAL_STICKS

    # ------------------------------------------------------------ lifecycle
    def connect(self, timeout: float = 30.0) -> None:
        self.conn = mavutil.mavlink_connection(self.url, source_system=255, source_component=190)
        self._watch_tcp_close()
        hb = self.conn.wait_heartbeat(timeout=timeout)
        if hb is None:
            raise TimeoutError(f"no heartbeat from {self.url}")
        # wait_heartbeat consumes the first HEARTBEAT, so record it here. Otherwise
        # last_heartbeat_t stays 0 until the next one and the arbiter refuses takeoff.
        with self._lock:
            self.state.last_heartbeat_t = time.monotonic()
            self.state.armed = bool(hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            self.state.mode = mavutil.mode_string_v10(hb)
        log.info("connected: sys %s comp %s", self.conn.target_system, self.conn.target_component)
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._gcs_heartbeat_loop, daemon=True).start()
        for msg_id, hz in STREAMS_HZ.items():
            self._command_long(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)

    def close(self) -> None:
        self._stop.set()
        self._closed.set()
        self._dead.set()
        if self.conn:
            try:
                self.conn.close()
            except Exception:
                pass

    def alive(self) -> bool:
        """False after close() or when the TCP peer has gone away."""
        return not self._closed.is_set() and not self._dead.is_set()

    def snapshot(self) -> VehicleState:
        with self._lock:
            return self.state.model_copy()

    def _watch_tcp_close(self) -> None:
        """pymavlink prints 'EOF on TCP socket' and keeps recv'ing. Mark the link dead instead."""
        conn = self.conn
        if conn is None or not hasattr(conn, "handle_eof"):
            return

        def _mark_dead(*_args, **_kwargs):
            self._dead.set()
            port = getattr(conn, "port", None)
            if port is not None:
                try:
                    port.close()
                except Exception:
                    pass
                conn.port = None

        conn.handle_eof = _mark_dead
        if hasattr(conn, "handle_disconnect"):
            conn.handle_disconnect = _mark_dead

    # ------------------------------------------------------------ background loops
    def _gcs_heartbeat_loop(self) -> None:
        """2 Hz ground heartbeat + 4 Hz stick keepalive.

        Heartbeat: if it stops (Pablo crash), ArduPilot's GCS failsafe lands the drone.
        Sticks: the drone has no RC receiver. ArduPilot FREEZES stick channels at the last value it got, and
        a released override makes them read as no-signal garbage. So we never release: we keep re-sending
        the current sticks (centred unless manual flying / assisted takeoff set them) every 0.25 s, well
        inside RC_OVERRIDE_TIME. If this loop dies, the sticks freeze at their last value until the GCS
        failsafe lands the drone, which is why manual flying uses LOITER (frozen stick = slow drift).
        """
        tick = 0
        while not self._stop.is_set() and not self._dead.is_set():
            try:
                with self._send_lock:
                    if tick % 2 == 0:
                        self.conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    self._send_sticks(*self._sticks)
            except Exception as e:  # noqa: BLE001 — socket died under us
                if self._stop.is_set() or self._dead.is_set():
                    return
                log.warning("gcs heartbeat send failed: %s", e)
                self._dead.set()
                return
            tick += 1
            time.sleep(0.25)

    def stop_heartbeat(self) -> None:
        """Test hook: simulate the laptop dying."""
        self._stop.set()

    def _rx_loop(self) -> None:
        while not self._closed.is_set() and not self._dead.is_set():
            try:
                msg = self.conn.recv_match(blocking=True, timeout=0.5)
            except OSError as e:
                if self._closed.is_set() or self._dead.is_set():
                    return
                log.warning("rx error: %s", e)
                self._dead.set()
                return
            except Exception as e:  # noqa: BLE001 — keep the link alive on garbage
                if self._closed.is_set() or self._dead.is_set():
                    return
                log.warning("rx error: %s", e)
                continue
            if self._dead.is_set():
                return
            if msg is None:
                continue
            self._handle(msg)

    def _handle(self, msg) -> None:
        t = msg.get_type()
        now = time.monotonic()
        with self._lock:
            s = self.state
            if t == "HEARTBEAT" and msg.get_srcSystem() == self.conn.target_system \
                    and msg.type != M.MAV_TYPE_GCS:
                s.last_heartbeat_t = now
                s.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                s.mode = mavutil.mode_string_v10(msg)
            elif t == "LOCAL_POSITION_NED":
                s.x, s.y, s.z = msg.x, msg.y, msg.z
            elif t == "ATTITUDE":
                s.yaw_deg = math.degrees(msg.yaw)
            elif t == "OPTICAL_FLOW":
                s.flow_quality = int(msg.quality)
            elif t in ("DISTANCE_SENSOR",):
                d = msg.current_distance / 100.0
                s.rangefinder_m = d
                s.rangefinder_ok = self.rf_min <= d <= self.rf_max
            elif t == "SYS_STATUS":
                bit = M.MAV_SYS_STATUS_PREARM_CHECK
                if msg.onboard_control_sensors_present & bit:
                    s.prearm_ok = bool(msg.onboard_control_sensors_health & bit)
                if msg.voltage_battery not in (0, 65535):
                    s.battery_v = msg.voltage_battery / 1000.0
                s.battery_pct = msg.battery_remaining if msg.battery_remaining >= 0 else None
            elif t == "GPS_GLOBAL_ORIGIN":
                s.origin_set = True
            elif t == "STATUSTEXT":
                self.statustext.append(msg.text)
                log.info("FC: %s", msg.text)
            # flow stability window (used by the arbiter's flow gate)
            good = s.flow_quality >= self.flow_quality_min and s.rangefinder_ok
            if good and s.flow_ok_since is None:
                s.flow_ok_since = now
            elif not good:
                s.flow_ok_since = None

    # ------------------------------------------------------------ low-level sends
    def _command_long(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0) -> None:
        with self._send_lock:
            self.conn.mav.command_long_send(self.conn.target_system, self.conn.target_component,
                                            cmd, 0, p1, p2, p3, p4, p5, p6, p7)

    def _position_target(self, mask, frame, x=0, y=0, z=0, vx=0, vy=0, vz=0, yaw_rate=0) -> None:
        with self._send_lock:
            self.conn.mav.set_position_target_local_ned_send(
                0, self.conn.target_system, self.conn.target_component, frame, mask,
                x, y, z, vx, vy, vz, 0, 0, 0, 0, math.radians(yaw_rate))

    # ------------------------------------------------------------ vehicle actions
    def set_origin(self) -> None:
        """Required with no GPS: give the EKF an origin, then make home = here."""
        lat, lon = self.origin_latlon
        with self._send_lock:
            self.conn.mav.set_gps_global_origin_send(self.conn.target_system, int(lat * 1e7),
                                                     int(lon * 1e7), 0)
        time.sleep(0.5)
        self._command_long(M.MAV_CMD_DO_SET_HOME, 1)
        self._command_long(M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN)

    def ensure_origin(self, timeout: float = 60.0) -> bool:
        """Retry set_origin until the vehicle confirms GPS_GLOBAL_ORIGIN (EKF ignores it until aligned)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.set_origin()
            if self.wait_for(lambda s: s.origin_set, 3):
                return True
        return False

    def set_mode(self, name: str) -> None:
        mapping = self.conn.mode_mapping()
        if name not in mapping:
            raise ValueError(f"unknown mode {name}")
        with self._send_lock:
            self.conn.set_mode(mapping[name])

    def arm(self) -> None:
        self._command_long(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def disarm(self, force: bool = False) -> None:
        self._command_long(M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196 if force else 0)

    def takeoff(self, alt: float) -> None:
        self._command_long(M.MAV_CMD_NAV_TAKEOFF, p7=alt)

    def rc_sticks(self, roll: int = 1500, pitch: int = 1500, throttle: int = 1500, yaw: int = 1500) -> None:
        """Set all four stick channels (PWM 1000-2000) and send them now; the keepalive re-sends them.

        Always all four: with no RC receiver, any channel we leave alone reads as garbage, which ArduPilot
        can take as full stick deflection (seen in SITL: 2 m drift on takeoff when only throttle was set).
        """
        sticks = tuple(int(min(max(v, 1000), 2000)) for v in (roll, pitch, throttle, yaw))
        self._sticks = sticks
        with self._send_lock:
            self._send_sticks(*sticks)

    def neutral_sticks(self) -> None:
        """Centre all sticks (roll/pitch/yaw 1500, throttle 1500 = hold altitude in ALT_HOLD/LOITER)."""
        self.rc_sticks(*NEUTRAL_STICKS)

    def _send_sticks(self, roll: int, pitch: int, throttle: int, yaw: int) -> None:
        ign = 65535   # 'ignore' for channels 5-8
        self.conn.mav.rc_channels_override_send(self.conn.target_system, self.conn.target_component,
                                                roll, pitch, throttle, yaw, ign, ign, ign, ign)

    def rc_throttle(self, pwm: int) -> None:
        """Throttle with roll/pitch/yaw centred. 0 = back to neutral sticks (never a release)."""
        if pwm == 0:
            self.neutral_sticks()
        else:
            self.rc_sticks(throttle=pwm)

    def takeoff_assisted(self, alt: float, handover_alt: float = 0.5, climb_pwm: int = 1800,
                         timeout: float = 30.0, cancel=None) -> tuple[bool, str]:
        """Flow-only takeoff. ArduPilot refuses to arm in GUIDED without a position estimate
        ("Need Position Estimate") and flow can't give one on the ground, so:
        ALT_HOLD arm -> climb on RC-override throttle -> GUIDED once flow is healthy -> climb to alt.

        SITL-verified. On the real drone, use the pilot-assisted version first (pilot climbs in ALT_HOLD on
        the radio and flips to GUIDED); validate this automatic path on hardware before relying on it.

        `cancel` (threading.Event): set it to abandon the takeoff (land/abort/kill came in). We then centre
        the sticks and change NO mode, so the LAND (or disarm) that cancelled us stands.
        """
        class Cancelled(Exception):
            pass

        def check():
            if cancel is not None and cancel.is_set():
                raise Cancelled

        def pump(pwm, secs):
            end = time.monotonic() + secs
            while time.monotonic() < end:
                check()
                self.rc_throttle(pwm)
                time.sleep(0.1)

        try:
            return self._takeoff_steps(alt, handover_alt, climb_pwm, timeout, pump, check)
        except Cancelled:
            self.neutral_sticks()
            return False, "takeoff cancelled"

    def _takeoff_steps(self, alt, handover_alt, climb_pwm, timeout, pump, check) -> tuple[bool, str]:
        self.set_mode("ALT_HOLD")
        if not self.wait_for(lambda s: s.mode == "ALT_HOLD", 3):
            return False, "could not enter ALT_HOLD"
        pump(1000, 1.0)                                   # throttle low to arm
        check()
        self.arm()
        if not self.wait_for(lambda s: s.armed, 5):
            self.rc_throttle(0)
            return False, f"arm refused: {self.statustext[-2:]}"
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            check()
            s = self.snapshot()
            if s.alt >= handover_alt and s.rangefinder_ok and s.flow_ok_since is not None:
                break
            self.rc_throttle(climb_pwm)
            time.sleep(0.1)
        else:
            pump(1500, 0.5)
            self.land()
            self.rc_throttle(0)
            return False, "climb timeout (flow/rangefinder never healthy) — landing"
        pump(1500, 0.5)                                   # hold altitude
        check()
        self.set_mode("GUIDED")
        end = time.monotonic() + 3
        while time.monotonic() < end and self.snapshot().mode != "GUIDED":
            check()
            self.rc_throttle(1500)
            time.sleep(0.1)
        self.rc_throttle(0)                               # hand the throttle back
        if self.snapshot().mode != "GUIDED":
            self.land()
            return False, "GUIDED handover refused — landing"
        check()
        climb = alt - self.snapshot().alt
        if climb > 0.05:
            self.move_body(0, 0, -climb)
        return True, "airborne in GUIDED"

    def land(self) -> None:
        self.set_mode("LAND")

    def move_body(self, dx: float, dy: float, dz: float) -> None:
        """Relative move from the current position/heading (fwd, right, down)."""
        self._position_target(MASK_POSITION_ONLY, M.MAV_FRAME_BODY_OFFSET_NED, dx, dy, dz)

    def velocity_body(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0) -> None:
        self._position_target(MASK_VELOCITY_YAWRATE, M.MAV_FRAME_BODY_OFFSET_NED,
                              vx=vx, vy=vy, vz=vz, yaw_rate=yaw_rate)

    def yaw_relative(self, deg: float, rate_dps: float = 30.0) -> None:
        self._command_long(M.MAV_CMD_CONDITION_YAW, abs(deg), rate_dps, 1 if deg >= 0 else -1, 1)

    def hold(self) -> None:
        self.velocity_body(0, 0, 0, 0)

    # ------------------------------------------------------------ waits (for scripts/tests)
    def wait_for(self, predicate, timeout: float, poll: float = 0.1) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate(self.snapshot()):
                return True
            time.sleep(poll)
        return False
