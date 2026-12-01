"""Voice controller: transcript -> grammar (tier 1) -> LLM (tier 2) -> Command(s) for the station.

- "abort" is always tier 1 and never waits for the LLM.
- Takeoff by voice needs a spoken confirmation ("take off" -> "confirm") within `confirm_window_s`.
- The LLM only TRANSLATES what was said into a structured command; it never decides safety.
  The arbiter does, so an unsafe request is refused with a reason the pilot can hear/see.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

from ground.arbiter import Command

from .grammar import Parsed, parse
from .llm import LLMClient, intent_to_parsed


@dataclass
class VoiceResult:
    text: str
    tier: str                         # "grammar" | "llm" | "none"
    commands: list[Command] = field(default_factory=list)
    reply: str = ""
    timings: dict = field(default_factory=dict)


class VoiceController:
    def __init__(self, llm: LLMClient | None = None, confirm_window_s: float = 6.0, clock=time.monotonic):
        self.llm = llm
        self.confirm_window_s = confirm_window_s
        self.clock = clock
        self._pending_takeoff_until: float | None = None

    def handle(self, text: str, t_input: float | None = None) -> VoiceResult:
        t0 = self.clock()
        t_input = t_input if t_input is not None else t0
        parsed = parse(text)
        tier = "grammar" if parsed else "none"
        reply = ""
        timings = {"grammar_s": self.clock() - t0}

        if parsed is None and self.llm is not None:
            t1 = self.clock()
            intent = self.llm.interpret(text)
            timings["llm_s"] = self.clock() - t1
            parsed = intent_to_parsed(intent) if intent else None
            reply = (intent or {}).get("reply", "") if isinstance(intent, dict) else ""
            tier = "llm" if parsed else "none"

        if parsed is None:
            return VoiceResult(text, "none", [], reply or "Sorry, I didn't understand that.", timings)

        cmds, msg = self._to_commands(parsed, t_input)
        return VoiceResult(text, tier, cmds, msg or reply, timings)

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
        c = Command(source="voice", action=p.action, dx=p.dx, dy=p.dy, dz=p.dz, yaw_deg=p.yaw_deg,
                    target=p.target, t_input=t_input)
        return [c], ""
