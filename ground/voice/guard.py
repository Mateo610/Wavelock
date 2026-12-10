"""Check the LLM's translation against the words actually said, before anything flies.

Measured on Pablo (qwen2.5:7b-instruct, 2026-12-10): on its own the LLM got 36 of 224 phrases WRONG,
mostly mirror-image signs ("turn left" -> turn right 90°, "go left" -> forward AND left) and invented
details (an extra 0.3 m climb nobody asked for, "follow him" -> Andy). Cheap word checks catch these:

  - negated sentences ("don't turn left") never become a movement (hold / land are fine);
  - a direction word that was said must agree with the sign the LLM chose (left vs right, up vs down,
    forward vs back, clockwise vs counter-clockwise), or the command is dropped;
  - an axis with no word for it at all is zeroed ("nudge toward the couch on your left" can't climb);
  - a named person must actually be in the sentence (fuzzy, so Whisper spellings still pass);
  - "stop following" needs a word about following; a bare "stop" is a hold;
  - a number that was said must be the number used ("move left two meters" can't become 0.6 m).
A dropped command is a MISS ("say that again") rather than the drone doing something else.
"""

from __future__ import annotations

import re
from collections.abc import Iterable

from .grammar import UNITS, Parsed, normalize

NEGATION = r"\b(don't|dont|do not|never|not|no)\b"
MOTION = {"move", "yaw", "follow", "goto_person", "orbit", "arm_takeoff"}
WORDS = {
    "left": r"\b(left|ccw)\b", "right": r"\b(right|cw)\b",
    "lateral": r"\b(left|right|side|sideways|strafe|over|ccw|cw)\b",
    "up": r"\b(up|upward|upwards|higher|climb|rise|ascend|raise|ceiling|roof|taller)\b",
    "down": r"\b(down|downward|downwards|lower|descend|drop|sink|floor|ground|shorter)\b",
    "fwd": r"\b(forward|forwards|ahead|closer|toward|towards|approach|front|nearer|in)\b",
    "back": r"\b(back|backward|backwards|away|retreat|further|farther)\b",
    "pilot": r"\b(me|us|myself|pilot)\b",
    "follow": r"\b(follow|following|chase|chasing|track|tracking|tail|tailing)\b",
}


def _has(t: str, key: str) -> bool:
    return re.search(WORDS[key], t) is not None


def _words(text: str) -> str:
    t = normalize(text)
    t = re.sub(r"\b(counter ?clockwise|anti ?clockwise)\b", "ccw", t)
    return re.sub(r"\bclockwise\b", "cw", t)


def _numbers(t: str) -> dict[str, list[float]]:
    """Distances (metres) and angles (degrees) said out loud, after number words became digits.
    A bare number counts as both (\"turn left 90\", \"go up 2\")."""
    out: dict[str, list[float]] = {"m": [], "deg": []}
    for m in re.finditer(r"(\d+(?:\.\d+)?) ?([a-z]+)?", t):
        v, unit = float(m.group(1)), m.group(2)
        if unit in UNITS:
            out["m"].append(v * UNITS[unit])
        elif unit in ("degree", "degrees", "deg"):
            out["deg"].append(v)
        else:
            out["m"].append(v)
            out["deg"].append(v)
    return out


def check(text: str, p: Parsed, names: Iterable[str] | None = None) -> tuple[Parsed | None, str]:
    """(the command, possibly with unrequested axes zeroed) or (None, why it was dropped)."""
    t = _words(text)
    if re.search(NEGATION, t) and p.action in MOTION:
        return None, "I heard a 'don't', so I'm not moving. Say what you want me to do."

    said = _numbers(t)
    if p.action in ("move", "yaw") and said:
        if p.action == "move":
            got = [abs(v) for v in (p.dx, p.dy, p.dz) if v]
            ok = not said["m"] or all(any(abs(g - s) <= max(0.03, 0.1 * s) for s in said["m"]) for g in got)
        else:
            ok = not said["deg"] or any(abs(abs(p.yaw_deg) - s) <= 3 for s in said["deg"])
        if not ok:
            return None, "I didn't get the distance right. Say it again?"

    if p.action == "move":
        for axis, pos, neg, any_key in (("dy", "right", "left", "lateral"), ("dz", "down", "up", None),
                                        ("dx", "fwd", "back", None)):
            v = getattr(p, axis)
            if not v:
                continue
            said_pos, said_neg = _has(t, pos), _has(t, neg)
            mentioned = _has(t, any_key) if any_key else (said_pos or said_neg)
            if not mentioned:
                setattr(p, axis, 0.0)                       # nobody asked for this axis
            elif (v > 0 and said_neg and not said_pos) or (v < 0 and said_pos and not said_neg):
                return None, "I got the direction mixed up. Say it again?"
        if not (p.dx or p.dy or p.dz):
            return None, "I couldn't tell which way. Say it again?"

    elif p.action == "yaw":
        if (p.yaw_deg > 0 and _has(t, "left") and not _has(t, "right")) or \
           (p.yaw_deg < 0 and _has(t, "right") and not _has(t, "left")):
            return None, "I got the direction mixed up. Say it again?"

    elif p.action == "stop_follow" and not _has(t, "follow"):
        return Parsed("hold"), ""

    elif p.action in ("follow", "goto_person", "orbit"):
        from .controller import match_name

        tokens = [w.strip("'") for w in t.split()]
        known = sorted({n.lower() for n in names}) if names is not None else None
        mentioned = []
        if known:
            for w in tokens:
                name, _ = match_name(re.sub(r"'s$", "", w), known)
                if name and name not in mentioned:
                    mentioned.append(name)
        target = (p.target or "pilot").lower()
        if target in ("pilot", "me", "us"):
            if len(mentioned) == 1 and not _has(t, "pilot"):
                p.target = mentioned[0]                     # "orbit Andy" came back as the pilot
            elif not _has(t, "pilot") and p.action != "follow":
                return None, "Who? Say 'me' or a name."
        else:
            heard = any(match_name(re.sub(r"'s$", "", w), [target])[0] for w in tokens)
            if not heard:
                return None, "I didn't catch who. Say their name again?"
    return p, ""
