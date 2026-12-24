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

EXT_RATIO = 1.12     # tip/PIP distance-from-wrist ratio above this = extended
CURL_RATIO = 1.05    # below this = curled; the gap up to EXT_RATIO is undecided
THUMB_EXT = 0.45     # thumb tip distance from index MCP, in palm lengths (wrist -> middle MCP)
THUMB_CURL = 0.35


@dataclass
class Hand:
    landmarks: list[tuple[float, float, float]]          # 21 x (x, y, z)
    handedness: str = "Right"
    score: float = 1.0


@dataclass
class Pose:
    name: str                       # open_palm | fist | steer | thumb | none
    direction: str | None = None    # up | down | left | right | forward (image/pilot frame)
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
    palm = max(_d(w, lm[9]), 1e-6)
    for name, (mcp, pip, _dip, tip) in FINGERS.items():
        r = _d(w, lm[tip]) / max(_d(w, lm[pip]), 1e-6)
        # Pointing at the lens foreshortens the finger, so the in-plane ratio looks curled.
        # Count it extended when the tip is closer to the camera and not folded back to the palm.
        toward = (r > CURL_RATIO
                  and lm[tip][2] < lm[mcp][2] - 0.25 * palm
                  and _d(lm[mcp], lm[tip]) < 0.55 * palm)
        if r >= EXT_RATIO or toward:
            out[name] = ("ext", min(1.0, max(0.55, (r - 1.05) / 0.2)) if r >= EXT_RATIO else 0.85)
        elif r <= CURL_RATIO:
            out[name] = ("curl", min(1.0, max(0.55, (1.12 - r) / 0.2)))
        else:
            out[name] = ("mid", 0.35)
    r = _d(lm[THUMB_TIP], lm[INDEX_MCP]) / palm
    if r >= THUMB_EXT:
        out["thumb"] = ("ext", min(1.0, (r - 0.40) / 0.15))
    elif r <= THUMB_CURL:
        out["thumb"] = ("curl", min(1.0, (0.40 - r) / 0.15))
    else:
        out["thumb"] = ("mid", 0.0)
    return out


def hand_facing(hand: Hand) -> str:
    """'palm' or 'back' toward the camera, from knuckle winding and MediaPipe handedness.

    The live camera is mirrored, matching MediaPipe's selfie handedness. A right palm
    has the index knuckle to the left of the pinky; showing the back of that hand swaps them.
    """
    lm = hand.landmarks
    wrist, index, pinky = lm[WRIST], lm[INDEX_MCP], lm[17]
    cross = (index[0] - wrist[0]) * (pinky[1] - wrist[1]) - (index[1] - wrist[1]) * (pinky[0] - wrist[0])
    if abs(cross) < 1e-5:
        return "unknown"
    palm_if_right = cross > 0
    if hand.handedness == "Left":
        palm_if_right = not palm_if_right
    return "palm" if palm_if_right else "back"


def _toward_camera(lm, extended: list[str]) -> bool:
    """True when the raised fingers point at the lens: short in the image, tip closer than the knuckle."""
    if not extended:
        return False
    palm = max(_d(lm[WRIST], lm[9]), 1e-6)
    votes = 0
    for name in extended:
        mcp, _pip, _dip, tip = FINGERS[name]
        xy = _d(lm[mcp], lm[tip])
        closer = (lm[tip][2] < lm[mcp][2] - 0.18 * palm
                  or lm[tip][2] < lm[WRIST][2] - 0.22 * palm)
        if xy < 0.70 * palm and (closer or xy < 0.42 * palm):
            votes += 1
    return votes >= max(1, (len(extended) + 1) // 2)


def classify(hand: Hand) -> Pose:
    lm = hand.landmarks
    if len(lm) != 21:
        return Pose("none")
    fs = finger_states(lm)
    st = {k: v[0] for k, v in fs.items()}
    names = ("index", "middle", "ring", "pinky")
    four = [st[f] for f in names]

    def conf(keys, direction_cert=1.0):
        return round(hand.score * min(fs[k][1] for k in keys) * direction_cert, 3)

    all_keys = ["index", "middle", "ring", "pinky", "thumb"]
    facing = hand_facing(hand)
    # Open palm is takeoff only when the palm faces the camera. The back of an open hand
    # is a 4-finger reverse/steer pose, not takeoff.
    if all(s == "ext" for s in four) and st["thumb"] == "ext" and facing != "back":
        return Pose("open_palm", None, conf(all_keys), {"fingers": st, "facing": facing})
    # Fist / thumb only when every finger is clearly folded. A half-open hand is not a kill.
    if all(s == "curl" for s in four):
        if st["thumb"] == "ext":
            d, c = _bin(_angle(lm[THUMB_MCP], lm[THUMB_TIP]))
            return Pose("thumb", d, conf(all_keys, c), {"fingers": st, "facing": facing})
        return Pose("fist", None, conf(all_keys), {"fingers": st, "facing": facing})
    extended = [f for f in names if st[f] == "ext"]
    others_clear = all(st[f] != "ext" for f in names if f not in extended)
    if extended and others_clear:
        tips = [lm[FINGERS[f][3]] for f in extended]
        tip_mid = (sum(p[0] for p in tips) / len(tips), sum(p[1] for p in tips) / len(tips))
        if len(extended) == 1:
            direction, cert = _bin(_angle(lm[FINGERS[extended[0]][0]], lm[FINGERS[extended[0]][3]]))
        else:
            direction, cert = _bin(_angle(lm[WRIST], tip_mid))
        keys = list(extended) + [f for f in names if f not in extended]
        return Pose("steer", direction, conf(keys, cert),
                    {"level": len(extended), "fingers": st, "facing": facing})
    if all(s == "ext" for s in four) and facing == "back":
        tips = [lm[FINGERS[f][3]] for f in names]
        tip_mid = (sum(p[0] for p in tips) / len(tips), sum(p[1] for p in tips) / len(tips))
        direction, cert = _bin(_angle(lm[WRIST], tip_mid))
        return Pose("steer", direction, conf(all_keys, cert),
                    {"level": 4, "fingers": st, "facing": facing})
    return Pose("none", detail={"fingers": st, "facing": facing})
