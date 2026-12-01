"""Synthetic MediaPipe-style hand landmarks for tests, SITL demos and development without a camera.

    synth_hand("point", "right")   -> Hand pointing to the pilot's right
    synth_hand("thumb", "up")      -> thumbs up
    synth_hand("open_palm")        -> open palm
"""

from __future__ import annotations

import math
import random

from .classifier import Hand

# Base pose: palm facing the camera, fingers pointing UP (image y is down, so up = -y).
_MCP = {"index": (-0.030, -0.090), "middle": (0.000, -0.100),
        "ring": (0.028, -0.095), "pinky": (0.055, -0.082)}
_THUMB_EXT = [(-0.030, -0.020), (-0.055, -0.040), (-0.075, -0.060), (-0.095, -0.080)]   # CMC, MCP, IP, TIP
_THUMB_CURL = [(-0.030, -0.020), (-0.045, -0.045), (-0.040, -0.070), (-0.025, -0.080)]


def _finger(mcp, extended: bool):
    x, y = mcp
    if extended:
        return [(x, y), (x, y - 0.035), (x, y - 0.060), (x, y - 0.082)]
    return [(x, y), (x, y - 0.030), (x, y - 0.012), (x, y + 0.006)]   # folds back toward the palm


def _base(fingers: dict[str, bool], thumb_ext: bool):
    pts = [(0.0, 0.0)]
    pts += _THUMB_EXT if thumb_ext else _THUMB_CURL
    for name in ("index", "middle", "ring", "pinky"):
        pts += _finger(_MCP[name], fingers[name])
    return pts


POSES = {
    "open_palm": (dict(index=True, middle=True, ring=True, pinky=True), True),
    "fist": (dict(index=False, middle=False, ring=False, pinky=False), False),
    "point": (dict(index=True, middle=False, ring=False, pinky=False), False),
    "vsign": (dict(index=True, middle=True, ring=False, pinky=False), False),
    "thumb": (dict(index=False, middle=False, ring=False, pinky=False), True),
}
_DIR_DEG = {"right": 0.0, "up": 90.0, "left": 180.0, "down": 270.0}


def _vec_angle(a, b):
    return math.degrees(math.atan2(-(b[1] - a[1]), b[0] - a[0]))


def synth_hand(pose: str, direction: str | None = None, center=(0.5, 0.5), scale=1.0,
               noise: float = 0.0, handedness: str = "Right", score: float = 0.97,
               rng: random.Random | None = None) -> Hand:
    fingers, thumb = POSES[pose]
    pts = _base(fingers, thumb)
    if direction is not None:
        if pose == "point":
            cur = _vec_angle(pts[5], pts[8])
        elif pose == "thumb":
            cur = _vec_angle(pts[2], pts[4])
        else:
            mid = ((pts[8][0] + pts[12][0]) / 2, (pts[8][1] + pts[12][1]) / 2)
            cur = _vec_angle(pts[0], mid)
        rot = math.radians(_DIR_DEG[direction] - cur)
        c, s = math.cos(rot), math.sin(rot)
        # rotate counter-clockwise in a y-up frame (yu = -y), then convert back to image y-down
        pts = [(x * c - (-y) * s, -(x * s + (-y) * c)) for x, y in pts]
    rng = rng or random.Random(0)
    lm = []
    for x, y in pts:
        nx = center[0] + x * scale + (rng.gauss(0, noise) if noise else 0.0)
        ny = center[1] + y * scale + (rng.gauss(0, noise) if noise else 0.0)
        lm.append((nx, ny, 0.0))
    return Hand(lm, handedness, score)
