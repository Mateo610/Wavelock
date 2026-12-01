"""Tier-2 voice understanding: a local LLM turns free-form phrasing into ONE structured intent.

The model is constrained with a JSON schema (Ollama `format`), and its output is validated again here.
Anything malformed or unknown becomes no command. The LLM translates; the arbiter decides safety.
"""

from __future__ import annotations

import json
import logging
import urllib.request
from typing import Protocol

from .grammar import Parsed

log = logging.getLogger(__name__)

INTENT_SCHEMA = {
    "type": "object",
    "properties": {
        "action": {"type": "string", "enum": ["move", "yaw", "hold", "land", "takeoff", "follow",
                                              "goto_person", "stop_follow", "none"]},
        "forward_m": {"type": "number"},
        "right_m": {"type": "number"},
        "up_m": {"type": "number"},
        "yaw_deg": {"type": "number"},
        "target": {"type": "string"},
        "reply": {"type": "string"},
    },
    "required": ["action", "reply"],
}

SYSTEM_PROMPT = """You convert one spoken instruction for a small indoor drone into JSON.
Output ONLY JSON matching the schema. Fields:
- action: move | yaw | hold | land | takeoff | follow | goto_person | stop_follow | none
- forward_m, right_m, up_m: metres in the drone's own frame (negative = back/left/down). "A little" ~ 0.25 m,
  "a bit more" ~ 0.25 m, no distance given ~ 0.5 m sideways/forward and 0.3 m up/down.
- yaw_deg: degrees, positive = turn right (clockwise), negative = turn left.
- target: person's name or description for follow / goto_person ("pilot" for "me").
- reply: one short sentence to say back to the pilot.
Translate faithfully, including large or unsafe distances: a separate safety system decides what is allowed.
If the instruction is not a drone command, use action "none" and explain briefly in reply.
Examples:
"scoot a bit to your left" -> {"action":"move","right_m":-0.25,"reply":"Moving left a little."}
"get a little closer to me" -> {"action":"move","forward_m":0.25,"reply":"Moving closer."}
"spin to face the window on your right" -> {"action":"yaw","yaw_deg":90,"reply":"Turning right."}
"keep an eye on Sarah" -> {"action":"follow","target":"Sarah","reply":"Following Sarah."}
"what's the weather" -> {"action":"none","reply":"I can only fly. Try a movement command."}"""

MAX_ABS = {"forward_m": 20.0, "right_m": 20.0, "up_m": 10.0, "yaw_deg": 360.0}   # sanity, not safety


class LLMClient(Protocol):
    def interpret(self, text: str) -> dict | None: ...


class OllamaClient:
    """Talks to Ollama's /api/chat (e.g. on Pablo over Tailscale: http://pablo:11434)."""

    def __init__(self, host: str = "http://localhost:11434", model: str = "qwen2.5:7b-instruct",
                 timeout_s: float = 8.0):
        self.host = host.rstrip("/")
        self.model = model
        self.timeout_s = timeout_s

    def build_request(self, text: str) -> dict:
        return {
            "model": self.model,
            "stream": False,
            "format": INTENT_SCHEMA,
            "options": {"temperature": 0},
            "keep_alive": "30m",
            "messages": [{"role": "system", "content": SYSTEM_PROMPT}, {"role": "user", "content": text}],
        }

    def interpret(self, text: str) -> dict | None:
        body = json.dumps(self.build_request(text)).encode()
        req = urllib.request.Request(f"{self.host}/api/chat", data=body,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
                content = json.loads(r.read())["message"]["content"]
            return validate_intent(json.loads(content))
        except Exception as e:  # noqa: BLE001 — any failure = no command
            log.warning("LLM failed: %s", e)
            return None


def validate_intent(d) -> dict | None:
    if not isinstance(d, dict) or d.get("action") not in INTENT_SCHEMA["properties"]["action"]["enum"]:
        return None
    out = {"action": d["action"], "reply": str(d.get("reply", ""))[:200]}
    for k, lim in MAX_ABS.items():
        v = d.get(k, 0)
        if not isinstance(v, int | float) or v != v or abs(v) > lim:      # wrong type / NaN / absurd
            return None
        out[k] = float(v)
    tgt = d.get("target")
    out["target"] = str(tgt)[:60] if tgt else None
    return out


def intent_to_parsed(intent: dict | None) -> Parsed | None:
    if not intent or intent["action"] == "none":
        return None
    a = intent["action"]
    if a == "takeoff":
        return Parsed("arm_takeoff")            # still needs the spoken "confirm"
    if a == "move":
        p = Parsed("move", dx=intent["forward_m"], dy=intent["right_m"], dz=-intent["up_m"])
        return p if (p.dx or p.dy or p.dz) else None
    if a == "yaw":
        return Parsed("yaw", yaw_deg=intent["yaw_deg"]) if intent["yaw_deg"] else None
    if a in ("follow", "goto_person"):
        return Parsed(a, target=intent.get("target") or ("pilot" if a == "follow" else None))
    return Parsed(a)                            # hold | land | stop_follow
