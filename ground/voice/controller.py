"""Voice controller: transcript -> grammar (tier 1) -> LLM (tier 2) -> Command(s) for the station.

- "abort" is always tier 1 and never waits for the LLM.
- Takeoff by voice needs a spoken confirmation ("take off" -> "confirm") within `confirm_window_s`.
- One command per sentence: "go up and turn left" gets "one at a time, please" instead of half of it.
- Names are checked against the face gallery (`names`): Whisper's "Andie" becomes the enrolled "andy";
  someone who isn't enrolled gets a clear "I don't know Bob" instead of a pointless 360° search.
- The LLM only TRANSLATES what was said into a structured command; it never decides safety.
  The arbiter does, so an unsafe request is refused with a reason the pilot can hear/see.
"""

from __future__ import annotations

import difflib
import re
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field

from ground.arbiter import Command

from .grammar import NOT_NAMES, Parsed, parse
from .guard import check
from .llm import LLMClient, intent_to_parsed

PILOT_WORDS = {"pilot", "me", "us", "the pilot", "you"}


@dataclass
class VoiceResult:
    text: str
    tier: str                         # "grammar" | "llm" | "none"
    commands: list[Command] = field(default_factory=list)
    reply: str = ""
    timings: dict = field(default_factory=dict)


class VoiceController:
    def __init__(self, llm: LLMClient | None = None, confirm_window_s: float = 6.0, clock=time.monotonic,
                 names: Callable[[], Iterable[str]] | None = None, grammar: bool = True):
        self.llm = llm
        self.confirm_window_s = confirm_window_s
        self.clock = clock
        self.names = names            # enrolled people; None = don't check names (e.g. sim ground truth)
        self.use_grammar = grammar    # False = LLM for everything but abort/confirm/cancel (evaluation)
        self._pending_takeoff_until: float | None = None

    def handle(self, text: str, t_input: float | None = None) -> VoiceResult:
        t0 = self.clock()
        t_input = t_input if t_input is not None else t0
        parsed = parse(text)
        if parsed is not None and not self.use_grammar and not (
                parsed.is_abort or parsed.is_confirm or parsed.is_cancel or parsed.is_noise):
            parsed = None
        tier = "grammar" if parsed else "none"
        reply = ""
        timings = {"grammar_s": self.clock() - t0}
        if parsed is not None and parsed.is_noise:
            return VoiceResult(text, "grammar", [], "", timings)
        if parsed is not None and parsed.is_compound:
            self._pending_takeoff_until = None
            return VoiceResult(text, "grammar", [], "One command at a time, please.", timings)

        if parsed is None and self.llm is not None:
            if self.names is not None and hasattr(self.llm, "names"):
                self.llm.names = sorted(self.names())
            t1 = self.clock()
            intent = self.llm.interpret(text)
            timings["llm_s"] = self.clock() - t1
            parsed = intent_to_parsed(intent) if intent else None
            reply = (intent or {}).get("reply", "") if isinstance(intent, dict) else ""
            if parsed is not None:                           # the LLM translates; words decide
                parsed, why = check(text, parsed, self.names() if self.names is not None else None)
                if parsed is None:
                    reply = why
            tier = "llm" if parsed else "none"

        if parsed is None:
            return VoiceResult(text, "none", [], reply or "Sorry, I didn't understand that.", timings)

        cmds, msg = self._to_commands(parsed, t_input)
        return VoiceResult(text, tier, cmds, msg or reply or describe(cmds), timings)

    # ------------------------------------------------------------------
    def _to_commands(self, p: Parsed, t_input: float) -> tuple[list[Command], str]:
        now = self.clock()
        if p.is_abort:
            self._pending_takeoff_until = None
            return [Command(source="abort", action="abort", t_input=t_input)], "Aborting — landing now."
        if p.is_cancel:
            self._pending_takeoff_until = None
            return [], "Cancelled."
        if p.is_confirm:
            if self._pending_takeoff_until and now <= self._pending_takeoff_until:
                self._pending_takeoff_until = None
                return [Command(source="voice", action="arm_takeoff", confirmed=True, t_input=t_input)], \
                    "Taking off."
            return [], "Nothing to confirm."
        if p.action == "arm_takeoff":
            self._pending_takeoff_until = now + self.confirm_window_s
            return [], "Say 'confirm' to take off."
        self._pending_takeoff_until = None
        msg = ""
        if p.action in ("follow", "goto_person", "orbit"):
            p, msg = self._resolve_target(p)
            if p is None:
                return [], msg
        c = Command(source="voice", action=p.action, dx=p.dx, dy=p.dy, dz=p.dz, yaw_deg=p.yaw_deg,
                    target=p.target, t_input=t_input)
        return [c], msg

    def _resolve_target(self, p: Parsed) -> tuple[Parsed | None, str]:
        follow_like = p.action in ("follow", "orbit")
        raw = (p.target or ("pilot" if follow_like else "")).strip().lower()
        side = "left" if p.dy < 0 else "right"
        if follow_like and raw in PILOT_WORDS:
            p.target = "pilot"
            return p, "Following you." if p.action == "follow" else f"Circling you, to the {side}."
        who = re.sub(r"'s$", "", raw)
        if not re.fullmatch(r"[a-z][a-z'\-]*", who) or who in NOT_NAMES:
            return None, "I can follow you, or find an enrolled person by name."
        if self.names is None:
            p.target = who
            return p, ""
        known = sorted({n.lower() for n in self.names()})
        if not known:
            return None, "Nobody is enrolled yet (python -m ground.faces enroll NAME photos... --consent)."
        name, alternatives = match_name(who, known)
        if name is None:
            if alternatives:
                return None, f"Did you mean {' or '.join(a.title() for a in alternatives)}?"
            return None, f"I don't know {who.title()}. I know {', '.join(n.title() for n in known)}."
        p.target = name
        verb = {"follow": "Following", "goto_person": "Going to", "orbit": "Circling"}[p.action]
        return p, f"{verb} {name.title()}" + (f", to the {side}." if p.action == "orbit" else ".")


def _name_key(s: str) -> str:
    return re.sub(r"(ie|ey|ee|y|i)$", "", s)            # Andy / Andie / Andi / Andey


def match_name(heard: str, known: list[str]) -> tuple[str | None, list[str]]:
    """Map what Whisper wrote to an enrolled name. Returns (name, []) or (None, close alternatives)."""
    if heard in known:
        return heard, []
    by_key = [k for k in known if _name_key(k) == _name_key(heard)]
    if len(by_key) == 1:
        return by_key[0], []
    close = difflib.get_close_matches(heard, known, n=2, cutoff=0.75)
    if len(close) == 1:
        return close[0], []
    if len(close) == 2:
        r = [difflib.SequenceMatcher(None, heard, c).ratio() for c in close]
        if r[0] - r[1] > 0.1:
            return close[0], []
        return None, close
    return None, by_key


def describe(cmds: list[Command]) -> str:
    """Short confirmation of what's being sent, for the dashboard (and later, speech)."""
    if not cmds:
        return ""
    c = cmds[0]
    if c.action == "move":
        parts = []
        for v, pos, neg in ((c.dx, "forward", "back"), (c.dy, "right", "left"), (-c.dz, "up", "down")):
            if v:
                parts.append(f"{pos if v > 0 else neg} {abs(v):.2g} m")
        return "Moving " + ", ".join(parts) + "."
    if c.action == "yaw":
        return f"Turning {'right' if c.yaw_deg > 0 else 'left'} {abs(c.yaw_deg):.0f}°."
    return {"hold": "Holding.", "land": "Landing.", "stop_follow": "Stopped following.",
            "follow": "Following.", "goto_person": f"Going to {c.target}."}.get(c.action, "")
