"""Shared data types for person detection, tracking and following."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Detection:
    """A person in one camera frame. Box in normalised image coords (0..1), top-left origin."""

    x: float
    y: float
    w: float
    h: float
    score: float
    name: str | None = None          # identity, when something can tell (sim ground truth, face matcher)

    @property
    def cx(self) -> float:
        return self.x + self.w / 2

    @property
    def cy(self) -> float:
        return self.y + self.h / 2

    @property
    def area(self) -> float:
        return self.w * self.h


@dataclass
class Track:
    id: int
    det: Detection
    first_t: float
    last_t: float
    hits: int = 1
    names: dict[str, int] = field(default_factory=dict)     # votes: identity can flicker frame to frame

    @property
    def name(self) -> str | None:
        if not self.names:
            return None
        best = max(self.names, key=self.names.get)
        return best if self.names[best] >= 2 else None


@dataclass
class CameraModel:
    """Pinhole model of the forward FPV camera (same numbers as the Gazebo model)."""

    hfov_deg: float = 103.0           # = sim/gazebo/make_model.py (1.80 rad). Re-measure on the WiFiLink
    aspect: float = 16 / 9
    tilt_up_deg: float = 10.0
