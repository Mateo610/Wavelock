"""Tier-1 voice grammar: fast, predictable parsing of the core commands (no LLM).

Anything this grammar can't parse goes to the LLM tier. "abort" is always handled here, instantly.
Body frame: dx forward, dy right, dz DOWN (metres); yaw_deg + = clockwise (right).
"""

from __future__ import annotations

import re
from dataclasses import dataclass

DEFAULT_STEP = {"horizontal": 0.5, "vertical": 0.3, "small": 0.25, "yaw": 45.0}

NUM_WORDS = {
    "zero": 0, "half": 0.5, "a half": 0.5, "one": 1, "a": 1, "an": 1, "two": 2, "three": 3, "four": 4,
    "five": 5, "six": 6, "seven": 7, "eight": 8, "nine": 9, "ten": 10, "fifteen": 15, "twenty": 20,
    "thirty": 30, "forty five": 45, "forty-five": 45, "forty": 40, "sixty": 60, "ninety": 90,
    "one eighty": 180, "one hundred eighty": 180, "a hundred eighty": 180,
}
UNITS = {"m": 1.0, "meter": 1.0, "meters": 1.0, "metre": 1.0, "metres": 1.0,
         "cm": 0.01, "centimeter": 0.01, "centimeters": 0.01, "centimetre": 0.01, "centimetres": 0.01,
         "ft": 0.3048, "foot": 0.3048, "feet": 0.3048, "inch": 0.0254, "inches": 0.0254}

_NUM_ALTS = "|".join(sorted((re.escape(k) for k in NUM_WORDS), key=len, reverse=True))
_NUM = r"(?P<num>\d+(?:\.\d+)?|" + _NUM_ALTS + r")"
_UNIT = r"(?P<unit>" + "|".join(sorted(UNITS, key=len, reverse=True)) + r")"
_SMALL = r"(?P<small>a (?:little|bit|touch|tad)(?: bit)?|slightly|a little bit)"

DIRS = {
    "left": ("dy", -1, "horizontal"), "right": ("dy", 1, "horizontal"),
    "forward": ("dx", 1, "horizontal"), "forwards": ("dx", 1, "horizontal"), "ahead": ("dx", 1, "horizontal"),
    "back": ("dx", -1, "horizontal"), "backward": ("dx", -1, "horizontal"),
    "backwards": ("dx", -1, "horizontal"),
    "up": ("dz", -1, "vertical"), "higher": ("dz", -1, "vertical"),
    "down": ("dz", 1, "vertical"), "lower": ("dz", 1, "vertical"),
}
_DIR = r"(?P<dir>" + "|".join(sorted(DIRS, key=len, reverse=True)) + r")"


@dataclass
class Parsed:
    action: str
    dx: float = 0.0
    dy: float = 0.0
    dz: float = 0.0
    yaw_deg: float = 0.0
    target: str | None = None
    is_abort: bool = False
    is_confirm: bool = False
    is_cancel: bool = False


def _num(m) -> float | None:
    raw = m.group("num") if m and m.groupdict().get("num") else None
    if raw is None:
        return None
    return float(raw) if re.fullmatch(r"\d+(?:\.\d+)?", raw) else float(NUM_WORDS[raw])


def normalize(text: str) -> str:
    t = text.lower().strip()
    t = re.sub(r"[^\w\s\.\-']", " ", t)          # drop punctuation Whisper adds
    t = re.sub(r"(\d)\s*(m|cm|ft)\b", r"\1 \2", t)
    t = re.sub(r"\b(please|okay|ok|hey|drone|wavelock|now|just|can you|could you|would you)\b", " ", t)
    t = re.sub(r"\b(take off|takeoff|take-off)\b", "takeoff", t)
    return re.sub(r"\s+", " ", t).strip(" .")


def parse(text: str) -> Parsed | None:
    t = normalize(text)
    if not t:
        return None

    if re.search(r"\b(abort|emergency|mayday)\b", t):
        return Parsed("abort", is_abort=True)
    if re.fullmatch(r"(yes )?(confirm(ed)?|affirmative|do it|go ahead|yes)( takeoff)?", t):
        return Parsed("confirm", is_confirm=True)
    if re.fullmatch(r"(cancel|never ?mind|no|negative)( that)?", t):
        return Parsed("cancel", is_cancel=True)
    if re.search(r"\bstop following\b|\bstop tracking\b", t):
        return Parsed("stop_follow")
    if re.fullmatch(r"(stop|hold|freeze|stay|hover|wait)( (there|still|position|it))?", t):
        return Parsed("hold")
    if re.search(r"\b(land|come down|touch down|set down|landing)\b", t):
        return Parsed("land")
    if re.fullmatch(r"(go )?(takeoff|launch|lift off|liftoff|fly up and hover)", t):
        return Parsed("arm_takeoff")

    m = re.fullmatch(r"follow (?:me|the pilot)", t)
    if m:
        return Parsed("follow", target="pilot")
    m = re.fullmatch(r"follow (?P<who>.+)", t)
    if m:
        return Parsed("follow", target=m.group("who").strip())
    m = re.fullmatch(r"(?:go|fly|head|move) (?:over )?to (?P<who>[a-z][a-z\s'\-]*)", t)
    if m and not re.fullmatch(r"(?:the )?(?:" + "|".join(DIRS) + r")(?: side)?", m.group("who").strip()):
        return Parsed("goto_person", target=m.group("who").strip().title())

    if re.search(r"\bturn around\b|\bface the other way\b", t):
        return Parsed("yaw", yaw_deg=180.0)
    m = re.fullmatch(
        rf"(?:turn|rotate|yaw|spin)(?: to the)? (?P<side>left|right)(?: (?:by )?{_NUM}(?: degrees?)?)?", t)
    if m:
        deg = _num(m) or DEFAULT_STEP["yaw"]
        return Parsed("yaw", yaw_deg=deg if m.group("side") == "right" else -deg)

    if re.fullmatch(r"back (?:up|off|away)", t):
        return Parsed("move", dx=-DEFAULT_STEP["horizontal"])
    # moves: "[move|go|fly|go a little] <dir> [N unit | a little]"  /  "climb", "descend"
    t2 = re.sub(r"\b(climb|rise|ascend)\b", "up", t)
    t2 = re.sub(r"\b(descend|drop)\b", "down", t2)
    m = re.fullmatch(
        rf"(?:(?:move|go|fly|scoot|slide|come|back up|step)\s+)?(?:{_SMALL}\s+)?(?:to the\s+)?{_DIR}"
        rf"(?:\s+(?:by\s+)?(?:{_NUM}\s*{_UNIT}?|(?P<small2>a (?:little|bit|touch|tad)(?: bit)?|slightly)))?",
        t2)
    if m:
        axis, sign, kind = DIRS[m.group("dir")]
        n = _num(m)
        if n is not None:
            dist = n * UNITS.get(m.group("unit") or "m", 1.0)
        elif m.group("small") or m.group("small2"):
            dist = DEFAULT_STEP["small"]
        else:
            dist = DEFAULT_STEP[kind]
        p = Parsed("move")
        setattr(p, axis, round(sign * dist, 3))
        return p
    return None
