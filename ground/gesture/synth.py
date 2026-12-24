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


def _finger(mcp, extended: bool, toward_camera: bool = False):
    x, y = mcp
    if extended and toward_camera:
        # Tip stays near the knuckle in the image and closer to the camera (smaller z).
        return [(x, y, 0.0), (x, y - 0.006, -0.02), (x, y - 0.010, -0.04), (x, y - 0.014, -0.07)]
    if extended:
        return [(x, y, 0.0), (x, y - 0.035, 0.0), (x, y - 0.060, 0.0), (x, y - 0.082, 0.0)]
    return [(x, y, 0.0), (x, y - 0.030, 0.0), (x, y - 0.012, 0.0), (x, y + 0.006, 0.0)]


def _base(fingers: dict[str, bool], thumb_ext: bool, toward_camera: bool = False):
    pts = [(0.0, 0.0, 0.0)]
    thumb = _THUMB_EXT if thumb_ext else _THUMB_CURL
    pts += [(x, y, 0.0) for x, y in thumb]
    for name in ("index", "middle", "ring", "pinky"):
        pts += _finger(_MCP[name], fingers[name], toward_camera)
    return pts


POSES = {
    "open_palm": (dict(index=True, middle=True, ring=True, pinky=True), True),
    "fist": (dict(index=False, middle=False, ring=False, pinky=False), False),
    "point": (dict(index=True, middle=False, ring=False, pinky=False), False),
    "vsign": (dict(index=True, middle=True, ring=False, pinky=False), False),
    "three": (dict(index=True, middle=True, ring=True, pinky=False), False),
    "four": (dict(index=True, middle=True, ring=True, pinky=True), False),
    "thumb": (dict(index=False, middle=False, ring=False, pinky=False), True),
}
_DIR_DEG = {"right": 0.0, "up": 90.0, "left": 180.0, "down": 270.0}


def _vec_angle(a, b):
    return math.degrees(math.atan2(-(b[1] - a[1]), b[0] - a[0]))


def synth_hand(pose: str, direction: str | None = None, center=(0.5, 0.5), scale=1.0,
               noise: float = 0.0, handedness: str = "Right", score: float = 0.97,
               rng: random.Random | None = None, back: bool = False) -> Hand:
    fingers, thumb = POSES[pose]
    toward = direction == "forward"
    pts = _base(fingers, thumb, toward)
    if handedness == "Left":
        pts = [(-x, y, z) for x, y, z in pts]
    if back:
        pts = [(-x, y, z) for x, y, z in pts]
    if direction is not None and not toward:
        if pose == "point":
            cur = _vec_angle(pts[5], pts[8])
        elif pose == "thumb":
            cur = _vec_angle(pts[2], pts[4])
        else:
            tips = [pts[i] for i, name in zip((8, 12, 16, 20), ("index", "middle", "ring", "pinky"))
                    if fingers[name]]
            mid = (sum(p[0] for p in tips) / len(tips), sum(p[1] for p in tips) / len(tips))
            cur = _vec_angle(pts[0], mid)
        rot = math.radians(_DIR_DEG[direction] - cur)
        c, s = math.cos(rot), math.sin(rot)
        # rotate counter-clockwise in a y-up frame (yu = -y), then convert back to image y-down
        pts = [(x * c - (-y) * s, -(x * s + (-y) * c), z) for x, y, z in pts]
    rng = rng or random.Random(0)
    lm = []
    for x, y, z in pts:
        nx = center[0] + x * scale + (rng.gauss(0, noise) if noise else 0.0)
        ny = center[1] + y * scale + (rng.gauss(0, noise) if noise else 0.0)
        nz = z * scale + (rng.gauss(0, noise) if noise else 0.0)
        lm.append((nx, ny, nz))
    return Hand(lm, handedness, score)
