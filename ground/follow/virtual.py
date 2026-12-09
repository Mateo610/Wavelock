"""Virtual camera: people walking around the room, projected into the drone's camera from the drone's
REAL simulated pose (SITL telemetry). Lets the full follow loop fly in plain SITL with no GPU, using
exactly the projection the controller assumes.

What it can imitate, each optional so older scenarios stay as they were:
  - clothes: each person's shirt/pants colours become the same kind of colour signature the real camera
    computes, with lighting noise (so the tracker's re-identification is exercised);
  - people hiding each other (a nearer person covering most of a farther one) and furniture hiding people
    (`occluders`: tall wall segments such as a bookshelf or a doorway);
  - faces: with `face_range_m`, a name only comes through when the person is that close AND facing the
    drone (like the real face matcher); `face_conf` < 0.45 gives "might be X" instead of a name.
Without `face_range_m`, names are ground truth on every frame (the original behaviour).
"""

from __future__ import annotations

import math
import random
import time
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from ground.follow.appearance import signature_from_colours
from ground.follow.controller import _tan_half, project_y
from ground.follow.runner import Perception
from ground.follow.types import CameraModel, Detection


@dataclass
class VirtualPerson:
    name: str
    path: Callable[[float], tuple[float, float]]     # t (s since start) -> (north, east) metres
    height_m: float = 1.7
    width_m: float = 0.45
    shirt: tuple[int, int, int] | None = None      # BGR; None = no clothing signature
    pants: tuple[int, int, int] = (110, 70, 40)    # jeans
    face_conf: float = 1.0                         # how well the face matches the gallery (0.45+ = named)
    raised: Callable[[float], bool] | None = None  # t -> hand above the head (lock-on gesture)


def project(person_ne: tuple[float, float], height_m: float, width_m: float,
            drone_ne: tuple[float, float], yaw_deg: float, alt_m: float,
            cam: CameraModel) -> Detection | None:
    dn, de = person_ne[0] - drone_ne[0], person_ne[1] - drone_ne[1]
    yaw = math.radians(yaw_deg)
    fwd = math.cos(yaw) * dn + math.sin(yaw) * de
    right = -math.sin(yaw) * dn + math.cos(yaw) * de
    if fwd < 0.3:
        return None
    th, _ = _tan_half(cam)
    cx = 0.5 + (right / fwd) / (2 * th)
    half_w = (width_m / 2 / fwd) / (2 * th)
    x0, x1 = cx - half_w, cx + half_w
    y_top = project_y(math.degrees(math.atan2(height_m - alt_m, fwd)), cam)
    y_bot = project_y(math.degrees(math.atan2(-alt_m, fwd)), cam)
    x0, x1, y_top, y_bot = max(0.0, x0), min(1.0, x1), max(0.0, y_top), min(1.0, y_bot)
    if x1 - x0 < 0.01 or y_bot - y_top < 0.02:
        return None
    return Detection(x=x0, y=y_top, w=x1 - x0, h=y_bot - y_top, score=0.85)


def _segments_cross(p1, p2, q1, q2) -> bool:
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(q1, q2, p1), orient(q1, q2, p2)
    d3, d4 = orient(p1, p2, q1), orient(p1, p2, q2)
    return d1 * d2 < 0 and d3 * d4 < 0


class VirtualCamera:
    def __init__(self, link, people: list[VirtualPerson], cam: CameraModel | None = None,
                 noise: float = 0.004, dropout: float = 0.05, seed: int = 1,
                 occluders: list[tuple[tuple[float, float], tuple[float, float]]] | None = None,
                 face_range_m: float | None = None, people_occlude: bool = True):
        self.link = link
        self.people = people
        self.cam = cam or CameraModel()
        self.noise = noise
        self.dropout = dropout
        self.rng = random.Random(seed)
        self.np_rng = np.random.default_rng(seed)
        self.occluders = occluders or []          # wall segments (north, east) that hide people behind them
        self.face_range_m = face_range_m
        self.people_occlude = people_occlude
        self.t0 = time.monotonic()

    def positions(self, t: float | None = None) -> dict[str, tuple[float, float]]:
        t = (time.monotonic() - self.t0) if t is None else t
        return {p.name: p.path(t) for p in self.people}

    def __call__(self) -> Perception:
        now = time.monotonic()
        t = now - self.t0
        s = self.link.snapshot()
        drone = (s.x, s.y)
        seen = []
        for p in self.people:
            pos = p.path(t)
            if any(_segments_cross(drone, pos, a, b) for a, b in self.occluders):
                continue
            d = project(pos, p.height_m, p.width_m, drone, s.yaw_deg, s.alt, self.cam)
            if d is None or self.rng.random() < self.dropout:
                continue
            dist = math.hypot(pos[0] - drone[0], pos[1] - drone[1])
            seen.append((dist, p, pos, d))
        seen.sort(key=lambda x: x[0])                       # nearest first
        dets = []
        for dist, p, pos, d in seen:
            if self.people_occlude and any(_covered(d, nearer) > 0.6 for nearer in dets):
                continue
            j = self.rng.gauss
            d.x += j(0, self.noise)
            d.y += j(0, self.noise)
            if p.raised is not None:
                d.raised = bool(p.raised(t))
            if p.shirt is not None:
                d.feature = signature_from_colours(p.shirt, p.pants, self.np_rng)
            if self.face_range_m is None or (dist <= self.face_range_m and self._facing(p, t, pos, drone)):
                if p.face_conf >= 0.45:
                    d.name = p.name
                elif p.face_conf >= 0.35:
                    d.maybe = (p.name, p.face_conf)
            dets.append(d)
        return Perception(t=now, detections=dets)

    @staticmethod
    def _facing(p: VirtualPerson, t: float, pos, drone) -> bool:
        """Face visible: standing still (assume they look at the drone) or walking not away from it."""
        prev = p.path(max(0.0, t - 0.3))
        vn, ve = pos[0] - prev[0], pos[1] - prev[1]
        if math.hypot(vn, ve) < 0.03:
            return True
        return vn * (drone[0] - pos[0]) + ve * (drone[1] - pos[1]) > 0


def _covered(far: Detection, near: Detection) -> float:
    """Fraction of `far`'s box hidden behind `near`'s box."""
    x1, y1 = max(far.x, near.x), max(far.y, near.y)
    x2, y2 = min(far.x + far.w, near.x + near.w), min(far.y + far.h, near.y + near.h)
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    return inter / far.area if far.area > 0 else 0.0
