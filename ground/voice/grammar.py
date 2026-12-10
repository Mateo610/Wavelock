"""Tier-1 voice grammar: fast, predictable parsing of the core commands (no LLM).

Rule one: never WRONG. If a phrase isn't clearly one of ours, return None and let the LLM tier (or the
pilot repeating it) handle it. Measured on the labelled set in eval_set.py (python -m ground.voice.evaluate).

Order matters, safest first:
  abort (anywhere in the sentence)  >  hold ("stop", "wait", "whoa")  >  land (anywhere, unless negated)
  >  "one command at a time" (compound sentences)  >  negated sentences go to the LLM  >  everything else.
Numbers are spoken many ways ("half a meter", "one and a half", "point five", "twenty five", "one eighty"),
so number words are turned into digits first.

Body frame: dx forward, dy right, dz DOWN (metres); yaw_deg + = clockwise (right).
"""

from __future__ import annotations

import re
from dataclasses import dataclass

DEFAULT_STEP = {"horizontal": 0.5, "vertical": 0.3, "small": 0.25, "yaw": 45.0, "small_yaw": 20.0}

UNITS = {"m": 1.0, "meter": 1.0, "meters": 1.0, "metre": 1.0, "metres": 1.0,
         "cm": 0.01, "centimeter": 0.01, "centimeters": 0.01, "centimetre": 0.01, "centimetres": 0.01,
         "ft": 0.3048, "foot": 0.3048, "feet": 0.3048, "inch": 0.0254, "inches": 0.0254}
DEG_WORDS = {"degree", "degrees", "deg"}

SMALL_NUMS = {"zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7,
              "eight": 8, "nine": 9, "ten": 10, "eleven": 11, "twelve": 12, "thirteen": 13, "fourteen": 14,
              "fifteen": 15, "sixteen": 16, "seventeen": 17, "eighteen": 18, "nineteen": 19}
TENS = {"twenty": 20, "thirty": 30, "forty": 40, "fifty": 50, "sixty": 60, "seventy": 70, "eighty": 80,
        "ninety": 90}

DIRS = {
    "left": ("dy", -1, "horizontal"), "right": ("dy", 1, "horizontal"),
    "forward": ("dx", 1, "horizontal"), "forwards": ("dx", 1, "horizontal"), "ahead": ("dx", 1, "horizontal"),
    "straight ahead": ("dx", 1, "horizontal"), "straight forward": ("dx", 1, "horizontal"),
    "back": ("dx", -1, "horizontal"), "backward": ("dx", -1, "horizontal"),
    "backwards": ("dx", -1, "horizontal"),
    "up": ("dz", -1, "vertical"), "upward": ("dz", -1, "vertical"), "upwards": ("dz", -1, "vertical"),
    "higher": ("dz", -1, "vertical"),
    "down": ("dz", 1, "vertical"), "downward": ("dz", 1, "vertical"), "downwards": ("dz", 1, "vertical"),
    "lower": ("dz", 1, "vertical"),
}
SIDES = {"left": -1, "right": 1, "clockwise": 1, "counterclockwise": -1, "counter clockwise": -1,
         "anticlockwise": -1, "anti clockwise": -1}
NOT_NAMES = {"the", "a", "an", "your", "my", "him", "her", "them", "me", "us", "it", "someone", "somebody",
             "everyone", "anybody", "anyone", "there", "here", "that", "this"} | set(DIRS) | set(SIDES)


def _alt(words) -> str:
    return "|".join(sorted((re.escape(w) for w in words), key=len, reverse=True))


_NUM = r"\d+(?:\.\d+)?|\.\d+"
_UNIT = _alt(UNITS)
_SMALL = r"a little bit|a little|a bit|a tad|a touch|a smidge|a hair|slightly|little"
_DIR = _alt(DIRS)
_SIDE = _alt(SIDES)
_MOVE_VERBS = r"move|go|fly|head|scoot|slide|shift|step|drift|inch|nudge|strafe|come|get"
_YAW_VERBS = r"turn|rotate|yaw|spin|pivot|swivel|look"

FILLERS = (r"please|okay|ok|alright|all right|hey|drone|wavelock|now|just|uh+|um+|uhm|er|erm|so|"
           r"can you|could you|would you|will you|you can|i want you to|i need you to|go ahead and|"
           r"go and|come and|let's|lets|"
           r"about|roughly|approximately|more")
NOISE = re.compile(r"(thank you|thanks|thanks for watching|thank you for watching|you|bye|bye bye|music|"
                   r"subscribe|silence)( (so much|very much))?")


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
    is_compound: bool = False       # "go up and turn left": we do one command at a time
    is_noise: bool = False          # Whisper's "Thank you." on silence


# ---------------------------------------------------------------------- numbers
def _int_words(toks: list[str], i: int) -> tuple[float | None, int]:
    n, j, total, seen = len(toks), i, 0, False
    nxt = toks[j + 1] if j + 1 < n else ""
    if j < n and (toks[j] == "hundred" or (toks[j] in ("a", "one") and nxt == "hundred")):
        j += 1 if toks[j] == "hundred" else 2
        total, seen = 100, True
        if j < n and toks[j] == "and" and j + 1 < n and (toks[j + 1] in TENS or toks[j + 1] in SMALL_NUMS):
            j += 1
    elif j + 1 < n and toks[j] in SMALL_NUMS and 1 <= SMALL_NUMS[toks[j]] <= 9 and toks[j + 1] in TENS:
        total = SMALL_NUMS[toks[j]] * 100 + TENS[toks[j + 1]]          # "one eighty", "three sixty"
        return float(total), j + 2
    if j < n and toks[j] in TENS:
        total += TENS[toks[j]]
        j, seen = j + 1, True
        if j < n and toks[j] in SMALL_NUMS and 1 <= SMALL_NUMS[toks[j]] <= 9:
            total += SMALL_NUMS[toks[j]]
            j += 1
    elif j < n and toks[j] in SMALL_NUMS:
        total += SMALL_NUMS[toks[j]]
        j, seen = j + 1, True
    return (float(total), j) if seen else (None, i)


def _skip_of_a(toks: list[str], j: int) -> int:
    if j + 1 < len(toks) and toks[j] == "of" and toks[j + 1] in ("a", "an"):
        return j + 2
    if j < len(toks) and toks[j] in ("a", "an"):
        return j + 1
    return j


def _read_number(toks: list[str], i: int) -> tuple[float | None, int]:
    n, t = len(toks), toks[i]
    nxt = toks[i + 1] if i + 1 < n else ""
    if t == "half":
        return 0.5, _skip_of_a(toks, i + 1)
    if t in ("a", "an") and nxt == "half":
        return 0.5, i + 2
    if t in ("a", "an", "one") and nxt == "quarter":
        return 0.25, _skip_of_a(toks, i + 2)
    if t == "quarter":
        return 0.25, _skip_of_a(toks, i + 1)
    if t in SMALL_NUMS and nxt in ("quarter", "quarters"):
        return SMALL_NUMS[t] / 4, _skip_of_a(toks, i + 2)
    if t in ("a", "an") and (nxt in UNITS or nxt in DEG_WORDS):
        return 1.0, i + 1
    if t in ("a", "an") and nxt == "couple" and i + 2 < n:
        return 2.0, i + 3 if toks[i + 2] == "of" else i + 2
    if t == "point" and nxt in SMALL_NUMS and SMALL_NUMS[nxt] <= 9:
        val, j = 0.0, i
    elif re.fullmatch(_NUM, t):
        val, j = float(t), i + 1
    else:
        val, j = _int_words(toks, i)
        if val is None:
            return None, i
    if toks[j:j + 3] == ["and", "a", "half"]:
        val, j = val + 0.5, j + 3
    elif toks[j:j + 3] == ["and", "a", "quarter"]:
        val, j = val + 0.25, j + 3
    elif j < n and toks[j] == "point":
        digits, k = [], j + 1
        while k < n and (SMALL_NUMS.get(toks[k], 99) <= 9 or re.fullmatch(r"\d", toks[k])):
            digits.append(str(SMALL_NUMS.get(toks[k], toks[k])))
            k += 1
        if digits:
            val, j = float(f"{int(val)}.{''.join(digits)}"), k
    return val, j


def words_to_numbers(t: str) -> str:
    """'move one and a half meters' -> 'move 1.5 meters'; 'half a meter' -> '0.5 meter'."""
    toks, out, i = t.split(), [], 0
    while i < len(toks):
        val, j = _read_number(toks, i)
        if val is None or j == i:
            out.append(toks[i])
            i += 1
            continue
        out.append(f"{val:g}")
        i = j
    return " ".join(out)


def _unit_value(num: str | None, unit: str | None) -> float | None:
    if num is None:
        return None
    return float(num) * UNITS.get(unit or "m", 1.0)


# ---------------------------------------------------------------------- text clean-up
def normalize(text: str) -> str:
    t = text.lower().strip()
    t = t.replace("°", " degrees ").replace("’", "'")
    t = re.sub(r"(?<!\d)\.|\.(?!\d)", " ", t)           # sentence dots, but keep 0.5
    t = re.sub(r"[^\w\s\.\-']", " ", t)                   # other punctuation Whisper adds
    t = re.sub(r"\b(take off|takeoff|take-off)\b", "takeoff", t)
    t = re.sub(r"(?<=[a-z])-(?=[a-z])", " ", t)           # forty-five, counter-clockwise
    t = re.sub(r"(\d)\s*(m|cm|ft)\b", r"\1 \2", t)
    t = re.sub(rf"\b({FILLERS})\b", " ", t)
    t = re.sub(r"\s+", " ", t).strip()
    t = words_to_numbers(t)
    return re.sub(r"\blike (?=\.?\d)", "", t)              # "go left like a foot" (hedge, not a verb)


# ---------------------------------------------------------------------- the grammar
def parse(text: str) -> Parsed | None:
    t = normalize(text)
    if not t:
        return None
    if NOISE.fullmatch(t):
        return Parsed("none", is_noise=True)

    # --- safety words first
    if re.search(r"\b(abort|emergency|mayday)\b", t):
        return Parsed("abort", is_abort=True)
    if re.fullmatch(r"(?:yes |yeah |yep )?(?:confirm(?:ed)?|affirmative|do it|go ahead|yes|yeah|yep)"
                    r"(?: takeoff)?", t):
        return Parsed("confirm", is_confirm=True)
    if re.fullmatch(r"(?:cancel|never ?mind|no|nope|negative|forget it|don't)(?: that| it)?", t):
        return Parsed("cancel", is_cancel=True)
    if re.search(r"\b(?:stop|quit|end|cancel) (?:following|tracking)\b", t):
        return Parsed("stop_follow")
    hold_words = r"stop|hold|freeze|wait|whoa|woah|halt|pause|stay|hover|hang"
    if re.fullmatch(rf"(?:(?:{hold_words})(?: on| it| tight)? ?)+"
                    r"(?:(?:right )?(?:there|still|put|steady|here)|(?:your )?position|in place|moving)?", t):
        return Parsed("hold")
    negated = re.search(r"\b(don't|dont|do not|never|not)\b", t) is not None
    if not negated and (re.search(r"\b(land|landing)\b", t)
                        or re.fullmatch(r"(?:come|touch|set it|put it|bring it) down(?: here| there)?", t)):
        return Parsed("land")
    if re.search(r"\b(and then|then|and|after that|followed by)\b", t):
        return None if negated else Parsed("none", is_compound=True)
    if negated:
        return None                                      # "don't go left": let the LLM read it

    # --- takeoff
    if re.fullmatch(r"(?:time to )?(?:takeoff|launch|lift off|liftoff)", t):
        return Parsed("arm_takeoff")

    # --- orbit ("circle around me", "orbit Andy to the left")
    m = re.fullmatch(r"(?:orbit|circle)(?: around)?(?: (?P<who>me|us|the pilot|[a-z][a-z'\-]*))?"
                     r"(?: (?:to (?:the|your) )?(?P<side>left|right))?", t)
    if m and (m.group("who") or "me") not in NOT_NAMES - {"me", "us"}:
        who = m.group("who") or "me"
        return Parsed("orbit", target="pilot" if who in ("me", "us", "the pilot") else who,
                      dy=-1.0 if m.group("side") == "left" else 1.0)

    # --- follow / go to (names are checked against the face gallery by the controller)
    if re.fullmatch(r"(?:(?:start |keep )?(?:follow|track|tail)(?:ing)? (?:me|the pilot|us)(?: around)?"
                    r"|(?:come|stay) with me)", t):
        return Parsed("follow", target="pilot")
    m = re.fullmatch(r"(?:follow|track|tail) (?P<who>[a-z][a-z'\-]*)", t)
    if m:                       # one word; "follow the guy in red" goes to the LLM / gets a clear "can't"
        return Parsed("follow", target=m.group("who").strip())
    m = (re.fullmatch(r"(?:(?:go|fly|head|move|come)(?: over)? to|(?:go )?(?:find|see|visit)|"
                      r"(?:hover|go|fly|head|move|come)(?: over)? (?:near|next to|by|up to)) "
                      r"(?P<who>[a-z][a-z'\-]*)", t)
         or re.fullmatch(r"find where (?P<who>[a-z][a-z'\-]*) is", t))
    if m and m.group("who") not in NOT_NAMES:
        return Parsed("goto_person", target=re.sub(r"'s$", "", m.group("who")))

    # --- yaw
    if re.fullmatch(r"(?:turn|spin) around|(?:do )?(?:a )?180(?: degrees)?|face the other way", t):
        return Parsed("yaw", yaw_deg=180.0)
    m = re.fullmatch(rf"(?:(?:{_YAW_VERBS}|make|do|take)(?: a)? )?(?P<n>{_NUM}) turn"
                     rf"(?: to)?(?: the| your)? (?P<side>{_SIDE})", t)       # "a quarter turn to the left"
    if m and float(m.group("n")) <= 1:
        return Parsed("yaw", yaw_deg=SIDES[m.group("side")] * float(m.group("n")) * 360)
    m = (re.fullmatch(rf"(?:{_YAW_VERBS})(?: (?P<small0>{_SMALL}))?(?: to)?(?: the| your)? (?P<side>{_SIDE})"
                      rf"(?: (?:by )?(?P<n>{_NUM})(?: (?:degrees|degree|deg))?| (?P<small>{_SMALL}))?", t)
         or re.fullmatch(rf"(?:{_YAW_VERBS}) (?:by )?(?P<n>{_NUM})(?: (?:degrees|degree|deg))?"
                         rf"(?: to)?(?: the| your)? (?P<side>{_SIDE})", t))
    if m:
        gd = m.groupdict()
        deg = float(gd["n"]) if gd.get("n") else (
            DEFAULT_STEP["small_yaw"] if gd.get("small") or gd.get("small0") else DEFAULT_STEP["yaw"])
        return Parsed("yaw", yaw_deg=SIDES[m.group("side")] * deg)

    # --- moves
    t2 = re.sub(r"\b(?:towards?|to) the (?:ceiling|roof)\b", "up", t)
    t2 = re.sub(r"\b(?:towards?|to) the (?:floor|ground)\b", "down", t2)
    t2 = re.sub(r"\b(?:climb|rise|ascend|raise)(?: up)?\b", "up", t2)
    t2 = re.sub(r"\b(?:descend|drop|sink)(?: down)?\b", "down", t2)
    m = re.fullmatch(rf"back (?:up|off|away)(?: (?:(?P<n>{_NUM}) ?(?P<u>{_UNIT})?|(?P<small>{_SMALL})))?", t2)
    if m:
        dist = _unit_value(m.group("n"), m.group("u"))
        if dist is None:
            dist = DEFAULT_STEP["small"] if m.group("small") else DEFAULT_STEP["horizontal"]
        return Parsed("move", dx=-round(dist, 3))
    m = re.fullmatch(
        rf"(?:(?P<verb>{_MOVE_VERBS}) )?(?:(?P<small1>{_SMALL}) )?(?:(?P<n1>{_NUM}) ?(?P<u1>{_UNIT})? )?"
        rf"(?:(?:to|towards?) (?:the|your) )?(?P<dir>{_DIR})"
        rf"(?: (?:by )?(?:(?P<n2>{_NUM}) ?(?P<u2>{_UNIT})?|(?P<small2>{_SMALL})))?", t2)
    if m:
        verb, d = m.group("verb"), m.group("dir")
        if verb in ("come", "get") and DIRS[d][0] != "dz":
            return None                                  # "come back", "get closer": depends where you are
        if m.group("n1") and m.group("n2"):
            return None
        axis, sign, kind = DIRS[d]
        dist = _unit_value(m.group("n1"), m.group("u1"))
        if dist is None:
            dist = _unit_value(m.group("n2"), m.group("u2"))
        if dist is None:
            small = m.group("small1") or m.group("small2") or verb == "inch"
            dist = DEFAULT_STEP["small"] if small else DEFAULT_STEP[kind]
        p = Parsed("move")
        setattr(p, axis, round(sign * dist, 3))
        return p
    return None
