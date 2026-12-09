"""Virtual camera: people walking around the room, projected into the drone's camera from the drone's
REAL simulated pose (SITL telemetry). Lets the full follow loop fly in plain SITL with no GPU, using
exactly the projection the controller assumes. Names are ground truth (stands in for face matching).
"""

from __future__ import annotations

import math
import random
import time
from collections.abc import Callable
from dataclasses import dataclass

from ground.follow.controller import _tan_half, project_y
from ground.follow.runner import Perception
from ground.follow.types import CameraModel, Detection


@dataclass
class VirtualPerson:
    name: str
    path: Callable[[float], tuple[float, float]]     # t (s since start) -> (north, east) metres
    height_m: float = 1.7
    width_m: float = 0.45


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


class VirtualCamera:
    def __init__(self, link, people: list[VirtualPerson], cam: CameraModel | None = None,
                 noise: float = 0.004, dropout: float = 0.05, seed: int = 1):
        self.link = link
        self.people = people
        self.cam = cam or CameraModel()
        self.noise = noise
        self.dropout = dropout
        self.rng = random.Random(seed)
        self.t0 = time.monotonic()

    def positions(self, t: float | None = None) -> dict[str, tuple[float, float]]:
        t = (time.monotonic() - self.t0) if t is None else t
        return {p.name: p.path(t) for p in self.people}

    def __call__(self) -> Perception:
        now = time.monotonic()
        s = self.link.snapshot()
        dets = []
        for p in self.people:
            d = project(p.path(now - self.t0), p.height_m, p.width_m, (s.x, s.y), s.yaw_deg, s.alt, self.cam)
            if d is None or self.rng.random() < self.dropout:
                continue
            j = self.rng.gauss
            d.x += j(0, self.noise)
            d.y += j(0, self.noise)
            d.name = p.name
            dets.append(d)
        return Perception(t=now, detections=dets)
