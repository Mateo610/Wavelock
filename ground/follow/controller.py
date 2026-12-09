"""Turn the target person's box into body-frame velocity + yaw rate (pure math, no I/O).

Distance: at our 1 m flying height the camera (about 70 deg vertical view, tilted 10 deg up) cuts
off the feet of anyone closer than about 2.2 m, so "box height" is the wrong ruler exactly where we
follow. We use the drone's altitude (rangefinder) instead:
  - feet visible:  floor point below the camera  ->  d = alt / tan(depression angle)  (person-height free)
  - head visible:  top of head ~1.7 m           ->  d = (1.7 - alt) / tan(elevation angle)
  - neither:       too close: back off, never approach
Bearing comes from the box centre. We yaw to centre the person and drive to hold the follow distance.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ground.follow.types import CameraModel, Detection

PERSON_HEIGHT_M = 1.7
EDGE = 0.01                      # a box edge this close to the frame edge counts as cut off


@dataclass
class FollowGains:
    distance_m: float = 2.0          # keep this far away
    deadband_m: float = 0.25
    k_dist: float = 0.6              # (m/s) per metre of distance error
    max_fwd: float = 0.4             # m/s (arbiter clamps at 0.5 anyway)
    max_back: float = 0.3
    k_yaw: float = 1.2               # (deg/s) per degree of bearing error
    max_yaw_rate: float = 40.0       # deg/s (arbiter limit 60)
    yaw_deadband_deg: float = 3.0
    turn_first_deg: float = 25.0     # bearing error above this: turn, don't drive forward
    smoothing: float = 0.5           # 0 = none, ->1 = heavy low-pass on outputs


@dataclass
class VelocityCmd:
    vx: float
    vy: float
    vz: float
    yaw_rate: float
    distance_m: float | None
    bearing_deg: float


def _tan_half(cam: CameraModel) -> tuple[float, float]:
    th = math.tan(math.radians(cam.hfov_deg) / 2)
    return th, th / cam.aspect


def vfov_deg(cam: CameraModel) -> float:
    return math.degrees(2 * math.atan(_tan_half(cam)[1]))


def bearing_deg(det: Detection, cam: CameraModel) -> float:
    """Positive = person is to the right."""
    th, _ = _tan_half(cam)
    return math.degrees(math.atan((det.cx - 0.5) * 2 * th))


def elevation_deg(y_img: float, cam: CameraModel) -> float:
    """World elevation (deg above horizontal) of image row y (0 = top), level drone."""
    _, tv = _tan_half(cam)
    return math.degrees(math.atan((0.5 - y_img) * 2 * tv)) + cam.tilt_up_deg


def project_y(elev_deg: float, cam: CameraModel) -> float:
    """Inverse of elevation_deg: image row for a world elevation angle."""
    _, tv = _tan_half(cam)
    return 0.5 - math.tan(math.radians(elev_deg - cam.tilt_up_deg)) / (2 * tv)


def distance_m(det: Detection, cam: CameraModel, cam_height_m: float) -> float | None:
    """Horizontal distance to the person, or None if neither feet nor head are in frame (too close)."""
    if det.y + det.h < 1 - EDGE:                                    # feet visible
        dep = -elevation_deg(det.y + det.h, cam)
        if dep > 2.0 and cam_height_m > 0.15:
            return cam_height_m / math.tan(math.radians(dep))
    if det.y > EDGE:                                                # head visible
        elev = elevation_deg(det.y, cam)
        rise = PERSON_HEIGHT_M - cam_height_m
        if elev > 2.0 and rise > 0.15:
            return rise / math.tan(math.radians(elev))
    return None


class FollowController:
    def __init__(self, cam: CameraModel | None = None, gains: FollowGains | None = None):
        self.cam = cam or CameraModel()
        self.g = gains or FollowGains()
        self._vx = 0.0
        self._yr = 0.0

    def reset(self) -> None:
        self._vx = self._yr = 0.0

    def step(self, det: Detection, cam_height_m: float) -> VelocityCmd:
        g = self.g
        bearing = bearing_deg(det, self.cam)
        dist = distance_m(det, self.cam, cam_height_m)

        yr = 0.0 if abs(bearing) < g.yaw_deadband_deg else g.k_yaw * bearing
        yr = max(-g.max_yaw_rate, min(g.max_yaw_rate, yr))

        if dist is None:
            vx = -g.max_back / 2                       # can't range them: they're very close. Ease back
        else:
            err = dist - g.distance_m
            vx = 0.0 if abs(err) < g.deadband_m else g.k_dist * err
            vx = max(-g.max_back, min(g.max_fwd, vx))
        if abs(bearing) > g.turn_first_deg and vx > 0:
            vx = 0.0                                   # turn first; backing away is still allowed

        a = g.smoothing
        self._vx = a * self._vx + (1 - a) * vx
        self._yr = a * self._yr + (1 - a) * yr
        return VelocityCmd(vx=round(self._vx, 3), vy=0.0, vz=0.0, yaw_rate=round(self._yr, 2),
                           distance_m=None if dist is None else round(dist, 2), bearing_deg=round(bearing, 1))
