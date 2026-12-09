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
    maybe: tuple[str, float] | None = None   # face looks like (name, score) but not sure enough to say
    feature: object = None           # clothing colour signature (ground.follow.appearance), or None
    raised: bool | None = None       # hand raised above the head (lock-on gesture); None = not checked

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
    maybes: dict[str, int] = field(default_factory=dict)    # votes for "looks like X, not sure"
    feature: object = None                                  # running clothing signature
    confirmed: str | None = None                            # the pilot said "yes, that's Andy"
    rejected: set[str] = field(default_factory=set)         # the pilot said "no, that's not Andy"
    reidentified: int = 0                                   # times it came back after being lost
    raised_since: float | None = None                       # hand up continuously since (lock-on gesture)
    raised_last: float = 0.0

    def raised_for(self, t: float) -> float:
        """Seconds the hand has been up (short dropouts forgiven), 0 if it isn't."""
        if self.raised_since is None or t - self.raised_last > 0.5:
            return 0.0
        return t - self.raised_since

    @property
    def name(self) -> str | None:
        if self.confirmed:
            return self.confirmed
        votes = {n: c for n, c in self.names.items() if n not in self.rejected}
        if not votes:
            return None
        best = max(votes, key=votes.get)
        return best if votes[best] >= 2 else None

    @property
    def maybe(self) -> str | None:
        """A name the face suggests (2+ unsure sightings) that nobody has confirmed or rejected yet."""
        if self.name:
            return None
        votes = {n: c for n, c in self.maybes.items() if n not in self.rejected}
        if not votes:
            return None
        best = max(votes, key=votes.get)
        return best if votes[best] >= 2 else None


@dataclass
class CameraModel:
    """Pinhole model of the forward FPV camera (same numbers as the Gazebo model)."""

    hfov_deg: float = 103.0           # = sim/gazebo/make_model.py (1.80 rad). Re-measure on the WiFiLink
    aspect: float = 16 / 9
    tilt_up_deg: float = 10.0
