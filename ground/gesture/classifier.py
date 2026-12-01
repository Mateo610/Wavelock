"""Rule-based hand-pose classifier on MediaPipe's 21 hand landmarks.

Landmarks are normalized image coordinates (x right, y DOWN, z depth) from a mirrored ("selfie")
camera frame, so the pilot's right is image-right. Distances are ratios, so the classifier is
independent of hand size and distance from the camera.

Landmark indices: 0 wrist · thumb 1-4 · index 5-8 · middle 9-12 · ring 13-16 · pinky 17-20
(for each finger: MCP, PIP, DIP, TIP; for the thumb: CMC, MCP, IP, TIP).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

WRIST = 0
THUMB_MCP, THUMB_TIP = 2, 4
INDEX_MCP = 5
FINGERS = {"index": (5, 6, 7, 8), "middle": (9, 10, 11, 12),
           "ring": (13, 14, 15, 16), "pinky": (17, 18, 19, 20)}

EXT_RATIO = 1.20     # tip/PIP distance-from-wrist ratio above this = extended
CURL_RATIO = 1.00    # below this = curled
THUMB_EXT = 0.45     # thumb tip distance from index MCP, in palm lengths (wrist -> middle MCP)
THUMB_CURL = 0.35


@dataclass
class Hand:
    landmarks: list[tuple[float, float, float]]          # 21 x (x, y, z)
    handedness: str = "Right"
    score: float = 1.0


@dataclass
class Pose:
    name: str                       # open_palm | fist | point | vsign | thumb | none
    direction: str | None = None    # up | down | left | right (image/pilot frame)
    confidence: float = 0.0
    detail: dict = field(default_factory=dict)


def _d(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _angle(a, b) -> float:
    """Direction a->b in degrees, 0 = right, 90 = up (image y is down)."""
    return math.degrees(math.atan2(-(b[1] - a[1]), b[0] - a[0]))


def _bin(angle: float) -> tuple[str, float]:
    """Quantize to up/down/left/right; certainty 1.0 at the bin center, 0.5 at a bin edge."""
    a = angle % 360
    centers = {"right": 0, "up": 90, "left": 180, "down": 270}
    best, dev = None, 999.0
    for name, c in centers.items():
        dd = min(abs(a - c), 360 - abs(a - c))
        if dd < dev:
            best, dev = name, dd
    return best, max(0.0, 1.0 - 0.5 * dev / 45.0)


def finger_states(lm) -> dict[str, tuple[str, float]]:
    """Per finger: ('ext'|'curl'|'mid', certainty 0..1)."""
    out = {}
    w = lm[WRIST]
    for name, (_mcp, pip, _dip, tip) in FINGERS.items():
        r = _d(w, lm[tip]) / max(_d(w, lm[pip]), 1e-6)
        if r >= EXT_RATIO:
            out[name] = ("ext", min(1.0, (r - 1.1) / 0.2))
        elif r <= CURL_RATIO:
            out[name] = ("curl", min(1.0, (1.1 - r) / 0.2))
        else:
            out[name] = ("mid", 0.0)
    palm = max(_d(w, lm[9]), 1e-6)
    r = _d(lm[THUMB_TIP], lm[INDEX_MCP]) / palm
    if r >= THUMB_EXT:
        out["thumb"] = ("ext", min(1.0, (r - 0.40) / 0.15))
    elif r <= THUMB_CURL:
        out["thumb"] = ("curl", min(1.0, (0.40 - r) / 0.15))
    else:
        out["thumb"] = ("mid", 0.0)
    return out


def classify(hand: Hand) -> Pose:
    lm = hand.landmarks
    if len(lm) != 21:
        return Pose("none")
    fs = finger_states(lm)
    st = {k: v[0] for k, v in fs.items()}
    four = [st[f] for f in ("index", "middle", "ring", "pinky")]

    def conf(keys, direction_cert=1.0):
        return round(hand.score * min(fs[k][1] for k in keys) * direction_cert, 3)

    all_keys = ["index", "middle", "ring", "pinky", "thumb"]
    if all(s == "ext" for s in four) and st["thumb"] == "ext":
        return Pose("open_palm", None, conf(all_keys))
    if all(s == "curl" for s in four):
        if st["thumb"] == "ext":
            d, c = _bin(_angle(lm[THUMB_MCP], lm[THUMB_TIP]))
            return Pose("thumb", d, conf(all_keys, c))
        return Pose("fist", None, conf(all_keys))
    if st["index"] == "ext" and all(st[f] == "curl" for f in ("middle", "ring", "pinky")):
        d, c = _bin(_angle(lm[INDEX_MCP], lm[8]))
        return Pose("point", d, conf(["index", "middle", "ring", "pinky"], c))
    if st["index"] == "ext" and st["middle"] == "ext" and st["ring"] == "curl" and st["pinky"] == "curl":
        tip_mid = ((lm[8][0] + lm[12][0]) / 2, (lm[8][1] + lm[12][1]) / 2)
        d, c = _bin(_angle(lm[WRIST], tip_mid))
        return Pose("vsign", d, conf(["index", "middle", "ring", "pinky"], c))
    return Pose("none")
