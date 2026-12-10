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
                                              "goto_person", "orbit", "stop_follow", "none"]},
        "forward_m": {"type": "number"},
        "right_m": {"type": "number"},
        "up_m": {"type": "number"},
        "yaw_deg": {"type": "number"},
        "target": {"type": "string"},
        "reply": {"type": "string"},
    },
    "required": ["action", "reply"],
}

SYSTEM_PROMPT = """You convert ONE spoken instruction for a small indoor drone into JSON.
Output ONLY JSON matching the schema. Fields:
- action: move | yaw | hold | land | takeoff | follow | goto_person | orbit | stop_follow | none
- forward_m, right_m, up_m: metres in the drone's own frame (negative = back/left/down). It CAN climb
  and descend (up_m). Only fill the axes that were asked for; leave the others 0.
- yaw_deg: degrees, positive = turn right (clockwise), negative = turn left.
- target: for follow / goto_person: "pilot" for me/us/the pilot, otherwise a person's name.
- reply: one short sentence to say back to the pilot.
Rules:
- Distances: use what was said, converted to metres (1 foot = 0.3 m, 1 inch = 0.025 m). If vague:
  "a tiny bit" / "a hair" ~0.1 m, "a little" / "a bit" ~0.25 m, "a step" ~0.4 m, nothing said ~0.5 m
  forward/back/sideways and 0.3 m up/down. A quarter turn = 90 degrees, a half turn = 180, "a bit" ~20.
- Translate faithfully, even large or unsafe distances: a separate safety system decides what is allowed.
- ONE action only. If the sentence asks for two different things, use "none" with the reply
  "One command at a time, please." Exception: if landing is one of them, use "land".
- "Don't X" never means X. "Don't move" / "stay still" = hold; any other negation = none.
- stop / wait / hover / stay / "you can stop" = hold. stop_follow ONLY when following, chasing or
  tracking is mentioned.
- find X / where is X / go near X / hover near X = goto_person X.
- If your reply describes a movement, the action must be that movement (never "none").
- follow = keep going after someone; goto_person = go to them once and stop; orbit = circle around
  someone while facing them (right_m 1 = slide to the right, -1 = to the left; default right).
  Only use a name from the enrolled list (pick the one it sounds like); otherwise none, and say who
  you know.
- Places and objects are not people ("the kitchen", "the door"): none, unless they only give a direction
  ("the lamp on your right" = right).
- Not a drone command (questions, tricks, songs, leaving the room) = none, with a short reply.
Examples:
"shuffle a smidge to your left" -> {"action":"move","right_m":-0.1,"reply":"Moving left a touch."}
"come a little closer" -> {"action":"move","forward_m":0.25,"reply":"Moving closer."}
"rotate so the TV on your right is in front of you" -> {"action":"yaw","yaw_deg":90,"reply":"Turning right."}
"do a half turn" -> {"action":"yaw","yaw_deg":180,"reply":"Turning around."}
"keep tabs on Sarah" -> {"action":"follow","target":"Sarah","reply":"Following Sarah."}
"stop tailing me" -> {"action":"stop_follow","reply":"Stopped following."}
"climb and then spin right" -> {"action":"none","reply":"One command at a time, please."}
"don't go forward" -> {"action":"none","reply":"Okay, staying put."}
"fly into the hallway" -> {"action":"none","reply":"I can move by distance or go to a person, not to rooms."}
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
        self.names: list[str] = []        # enrolled people (set by the VoiceController before each call)

    def build_request(self, text: str) -> dict:
        system = SYSTEM_PROMPT + "\nEnrolled people: " + (", ".join(self.names) if self.names else "(none)")
        return {
            "model": self.model,
            "stream": False,
            "format": INTENT_SCHEMA,
            "options": {"temperature": 0},
            "keep_alive": "30m",
            "messages": [{"role": "system", "content": system}, {"role": "user", "content": text}],
        }

    def gpu_share(self) -> float | None:
        """Fraction of the loaded model that sits in GPU memory (Ollama /api/ps), None if unknown.
        Below 1.0 Ollama splits it with the CPU and every answer takes seconds instead of ~0.3 s."""
        import json
        import urllib.request

        try:
            with urllib.request.urlopen(f"{self.host}/api/ps", timeout=3) as r:
                models = json.loads(r.read()).get("models", [])
        except Exception:  # noqa: BLE001 - informational only
            return None
        for m in models:
            if m.get("name", "").startswith(self.model) or m.get("model", "").startswith(self.model):
                return (m.get("size_vram") or 0) / m["size"] if m.get("size") else None
        return None

    def gpu_warning(self) -> str | None:
        share = self.gpu_share()
        if share is None or share >= 0.99:
            return None
        return (f"{self.model} is only {share:.0%} on the GPU (the rest on the CPU): answers will take "
                f"seconds. Free GPU memory (nvidia-smi shows what uses it), then: ollama stop {self.model}")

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
    if a == "orbit":
        return Parsed(a, target=intent.get("target") or "pilot", dy=-1.0 if intent["right_m"] < 0 else 1.0)
    return Parsed(a)                            # hold | land | stop_follow
