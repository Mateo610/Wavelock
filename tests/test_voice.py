"""Voice tier tests: grammar, controller (confirmation, abort, LLM fallback), LLM validation, Ollama HTTP."""

import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

from ground.voice import OllamaClient, VoiceController, parse, validate_intent
from ground.voice.llm import INTENT_SCHEMA, intent_to_parsed


# ---------------------------------------------------------------- grammar
@pytest.mark.parametrize("text,action,field,value", [
    ("Take off.", "arm_takeoff", None, None),
    ("land", "land", None, None),
    ("Come down now", "land", None, None),
    ("stop", "hold", None, None),
    ("hold position", "hold", None, None),
    ("move right", "move", "dy", 0.5),
    ("go left 1 meter", "move", "dy", -1.0),
    ("fly forward five meters", "move", "dx", 5.0),
    ("back up", "move", "dx", -0.5),
    ("go back two feet", "move", "dx", -0.61),
    ("climb", "move", "dz", -0.3),
    ("go up a little", "move", "dz", -0.25),
    ("move up 50 cm", "move", "dz", -0.5),
    ("descend 0.2 meters", "move", "dz", 0.2),
    ("a little to the left", "move", "dy", -0.25),
    ("scoot a bit left", "move", "dy", -0.25),
    ("turn left", "yaw", "yaw_deg", -45.0),
    ("turn right 90 degrees", "yaw", "yaw_deg", 90.0),
    ("rotate left by forty five degrees", "yaw", "yaw_deg", -45.0),
    ("turn around", "yaw", "yaw_deg", 180.0),
    ("follow me", "follow", "target", "pilot"),
    ("follow the person in red", "follow", "target", "the person in red"),
    ("go to Andy", "goto_person", "target", "Andy"),
    ("fly over to sarah", "goto_person", "target", "Sarah"),
    ("stop following", "stop_follow", None, None),
])
def test_grammar(text, action, field, value):
    p = parse(text)
    assert p is not None and p.action == action
    if field:
        assert getattr(p, field) == value


@pytest.mark.parametrize("text", ["ABORT!", "abort abort", "emergency"])
def test_grammar_abort(text):
    assert parse(text).is_abort


@pytest.mark.parametrize("text", ["what is the weather", "do a flip", "", "um"])
def test_grammar_unknown(text):
    assert parse(text) is None


def test_go_to_direction_is_a_move_not_a_person():
    assert parse("go to the left").action == "move"


# ---------------------------------------------------------------- controller
class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class FakeLLM:
    def __init__(self, intent):
        self.intent, self.calls = intent, []

    def interpret(self, text):
        self.calls.append(text)
        return self.intent


def test_takeoff_needs_spoken_confirmation():
    clk = Clock()
    vc = VoiceController(clock=clk)
    r = vc.handle("take off")
    assert r.commands == [] and "confirm" in r.reply.lower()
    clk.t = 3.0
    r = vc.handle("confirm")
    assert len(r.commands) == 1 and r.commands[0].action == "arm_takeoff" and r.commands[0].confirmed


def test_confirmation_expires():
    clk = Clock()
    vc = VoiceController(clock=clk, confirm_window_s=6)
    vc.handle("take off")
    clk.t = 7.0
    assert vc.handle("confirm").commands == []


def test_other_command_clears_pending_takeoff():
    vc = VoiceController(clock=Clock())
    vc.handle("take off")
    vc.handle("move left")
    assert vc.handle("confirm").commands == []


def test_abort_never_calls_llm():
    llm = FakeLLM({"action": "move", "forward_m": 1, "right_m": 0, "up_m": 0, "yaw_deg": 0, "reply": ""})
    vc = VoiceController(llm=llm)
    r = vc.handle("abort")
    assert r.commands[0].source == "abort" and llm.calls == []


def test_grammar_first_then_llm():
    llm = FakeLLM({"action": "move", "forward_m": 0, "right_m": -0.25, "up_m": 0, "yaw_deg": 0,
                   "reply": "Moving left a little.", "target": None})
    vc = VoiceController(llm=llm)
    assert vc.handle("move right").tier == "grammar" and llm.calls == []
    r = vc.handle("could you nudge yourself toward the couch on your left")
    assert r.tier == "llm" and r.commands[0].dy == -0.25 and r.reply == "Moving left a little."


def test_llm_none_and_failure_give_no_command():
    assert VoiceController(llm=FakeLLM({"action": "none", "reply": "I can only fly."})) \
        .handle("what's the weather").commands == []
    assert VoiceController(llm=FakeLLM(None)).handle("blorp the flurb").commands == []


def test_llm_takeoff_still_needs_confirm():
    vc = VoiceController(llm=FakeLLM(validate_intent({"action": "takeoff", "reply": "ok"})), clock=Clock())
    r = vc.handle("get airborne")
    assert r.commands == [] and "confirm" in r.reply.lower()


# ---------------------------------------------------------------- LLM output validation
@pytest.mark.parametrize("bad", [
    None, "move", {"action": "fly_into_wall", "reply": ""}, {"reply": "x"},
    {"action": "move", "forward_m": "five", "reply": ""},
    {"action": "move", "forward_m": float("nan"), "reply": ""},
    {"action": "move", "forward_m": 1e6, "reply": ""},
])
def test_validate_rejects_bad_output(bad):
    assert validate_intent(bad) is None


def test_validate_keeps_large_but_sane_distance_for_the_arbiter_to_refuse():
    i = validate_intent({"action": "move", "forward_m": 5, "reply": "Flying forward 5 m."})
    p = intent_to_parsed(i)
    assert p.dx == 5.0          # the LLM translates; the arbiter will refuse (step > 1 m)


def test_request_uses_schema_and_zero_temperature():
    req = OllamaClient(model="m").build_request("hi")
    assert req["format"] == INTENT_SCHEMA and req["options"]["temperature"] == 0 and not req["stream"]


# ---------------------------------------------------------------- Ollama over real HTTP (fake server)
@pytest.fixture
def fake_ollama():
    received = {}

    class H(BaseHTTPRequestHandler):
        def do_POST(self):  # noqa: N802
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            received["body"] = body
            reply = {"action": "yaw", "yaw_deg": 90, "reply": "Turning right."}
            out = json.dumps({"message": {"role": "assistant", "content": json.dumps(reply)}}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(out)))
            self.end_headers()
            self.wfile.write(out)

        def log_message(self, *a):
            pass

    srv = HTTPServer(("127.0.0.1", 0), H)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    yield f"http://127.0.0.1:{srv.server_address[1]}", received
    srv.shutdown()


def test_ollama_client_end_to_end(fake_ollama):
    url, received = fake_ollama
    vc = VoiceController(llm=OllamaClient(host=url, model="qwen2.5:7b-instruct"))
    r = vc.handle("spin to face the window on your right")
    assert r.tier == "llm" and r.commands[0].action == "yaw" and r.commands[0].yaw_deg == 90
    assert received["body"]["model"] == "qwen2.5:7b-instruct"
    assert received["body"]["messages"][-1]["content"] == "spin to face the window on your right"


def test_ollama_unreachable_is_safe():
    vc = VoiceController(llm=OllamaClient(host="http://127.0.0.1:9", timeout_s=0.5))
    assert vc.handle("nudge left toward the lamp").commands == []
