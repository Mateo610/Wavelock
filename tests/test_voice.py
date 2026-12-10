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
    ("go to Andy", "goto_person", "target", "andy"),
    ("fly over to sarah", "goto_person", "target", "sarah"),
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


@pytest.mark.parametrize("text", ["what is the weather", "do a flip", "", "um", "follow the person in red",
                                  "go to the kitchen", "don't land", "come back"])
def test_grammar_unknown(text):
    assert parse(text) is None


@pytest.mark.parametrize("text,value", [
    ("half a meter", "0.5 meter"), ("one and a half meters", "1.5 meters"), ("point five m", "0.5 m"),
    ("twenty five cm", "25 cm"), ("one eighty", "180"), ("a hundred and twenty", "120"),
    ("three quarters of a meter", "0.75 meter"), ("a couple of feet", "2 feet"), ("a foot", "1 foot"),
    ("two point five", "2.5"), ("a little", "a little"),
])
def test_spoken_numbers(text, value):
    from ground.voice.grammar import words_to_numbers
    assert words_to_numbers(text) == value


def test_phrase_set_grammar_is_never_wrong_and_covers_its_tier():
    """The labelled set (ground/voice/eval_set.py): every grammar-tier phrase right, nothing ever WRONG."""
    from ground.voice.eval_set import ENROLLED
    from ground.voice.evaluate import evaluate

    rep = evaluate(lambda: VoiceController(names=lambda: ENROLLED))
    wrong = [(o.text, o.got) for o in rep.outcomes if o.verdict == "wrong"]
    missed = [o.text for o in rep.outcomes if o.verdict == "missed" and o.tier == "grammar"]
    assert wrong == [] and missed == []
    assert rep.total("llm") >= 40


def test_names_resolve_to_the_gallery():
    vc = VoiceController(names=lambda: ["andy", "matt", "sam"])
    for heard, want in [("go to Andie", "andy"), ("go to Mat", "matt"), ("find Sammy", "sam"),
                        ("follow Andy", "andy")]:
        r = vc.handle(heard)
        assert r.commands and r.commands[0].target == want, (heard, r)
    r = vc.handle("go to Bob")
    assert r.commands == [] and "don't know Bob" in r.reply and "Andy" in r.reply
    r = VoiceController(names=lambda: []).handle("go to Andy")
    assert r.commands == [] and "enrolled" in r.reply


def test_ambiguous_name_asks():
    r = VoiceController(names=lambda: ["mia", "mya"]).handle("go to Miya")
    assert r.commands == [] and r.reply.startswith("Did you mean")


def test_one_command_at_a_time():
    r = VoiceController().handle("go up and turn left")
    assert r.commands == [] and "one command at a time" in r.reply.lower()
    assert VoiceController().handle("move left then land").commands[0].action == "land"


def test_whisper_silence_hallucination_is_ignored_quietly():
    llm = FakeLLM({"action": "move", "forward_m": 1, "right_m": 0, "up_m": 0, "yaw_deg": 0, "reply": ""})
    r = VoiceController(llm=llm).handle("Thank you.")
    assert r.commands == [] and r.reply == "" and llm.calls == []


def test_replies_say_what_is_being_sent():
    assert VoiceController().handle("go left half a meter").reply == "Moving left 0.5 m."
    assert VoiceController().handle("turn right 90 degrees").reply == "Turning right 90°."


def test_llm_gets_the_enrolled_names():
    c = OllamaClient()
    c.names = ["andy", "sam"]
    assert "Enrolled people: andy, sam" in c.build_request("x")["messages"][0]["content"]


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


def test_evaluator_counts_a_wrong_llm_answer():
    from ground.voice.evaluate import evaluate

    def one(case, intent):
        full = {"action": "none", "forward_m": 0, "right_m": 0, "up_m": 0, "yaw_deg": 0, "target": None,
                "reply": "", **intent}
        rep = evaluate(lambda: VoiceController(llm=FakeLLM(full), grammar=False), [case])
        return rep.outcomes[0].verdict

    # wrong in ways the word checks can't see: too small a turn, a hold nobody asked for
    assert one(("spin to face the window on your right", {"action": "yaw", "yaw": [60, 120]}, "llm"),
               {"action": "yaw", "yaw_deg": 45}) == "wrong"
    assert one(("do a flip", {"action": "none"}, "llm"), {"action": "hold"}) == "wrong"
    # and one they do catch: right said, left done -> dropped, so only a miss
    assert one(("spin to face the window on your right", {"action": "yaw", "yaw": [60, 120]}, "llm"),
               {"action": "yaw", "yaw_deg": -90}) == "missed"


def test_evaluator_cli_grammar_only_passes():
    from ground.voice.evaluate import main
    assert main([]) == 0


def test_guard_turns_every_real_llm_mistake_into_a_miss():
    """Replay qwen2.5:7b's actual answers from Pablo (tests/data/llm_replay_qwen25_7b.json): with the
    LLM on its own it got 36 phrases WRONG. Through the word checks, none of them may still be wrong."""
    import json
    from pathlib import Path

    from ground.voice.eval_set import CASES, ENROLLED
    from ground.voice.evaluate import evaluate

    data = json.loads((Path(__file__).parent / "data" / "llm_replay_qwen25_7b.json").read_text())
    answers = data["answers"]

    class Replay:
        names: list[str] = []

        def interpret(self, text):
            return answers.get(text)

    cases = [c for c in CASES if c[0] in answers]
    assert len(cases) >= 45

    def run(grammar):
        rep = evaluate(lambda: VoiceController(llm=Replay(), names=lambda: ENROLLED, grammar=grammar), cases)
        return [(o.text, o.got) for o in rep.outcomes if o.verdict == "wrong"]

    assert run(grammar=True) == []          # as it flies: grammar first, LLM + word checks for the rest
    # the LLM alone: 34 of these 50 were wrong before the checks; what's left is default step sizes
    # (0.3 vs 0.5 m when no distance was said), hold-vs-move and a compound - all handled by the grammar
    assert len(run(grammar=False)) <= 17


@pytest.mark.parametrize("text,intent,ok", [
    ("turn left", {"action": "yaw", "yaw_deg": 90}, False),                       # mirror-image sign
    ("go left one meter", {"action": "move", "forward_m": -0.3}, False),         # wrong axis entirely
    ("nudge toward the couch on your left", {"action": "move", "right_m": -0.3, "up_m": 0.3}, True),
    ("don't turn left", {"action": "yaw", "yaw_deg": -45}, False),
    ("follow him", {"action": "follow", "target": "andy"}, False),                # invented a person
    ("go to Andie", {"action": "goto_person", "target": "andy"}, True),         # Whisper spelling: fine
])
def test_guard_cases(text, intent, ok):
    from ground.voice.guard import check
    from ground.voice.llm import intent_to_parsed

    full = {"forward_m": 0, "right_m": 0, "up_m": 0, "yaw_deg": 0, "target": None, "reply": "", **intent}
    p, why = check(text, intent_to_parsed(full), ["andy", "matt", "sam"])
    assert (p is not None) is ok, why
    if text.startswith("nudge"):
        assert p.dz == 0 and p.dy == -0.3                                          # unasked climb removed


def test_guard_bare_stop_is_a_hold_and_orbit_gets_the_named_person():
    from ground.voice.grammar import Parsed
    from ground.voice.guard import check

    assert check("you can stop now", Parsed("stop_follow"))[0].action == "hold"
    p, _ = check("orbit Andy", Parsed("orbit", target="pilot", dy=1.0), ["andy", "sam"])
    assert p.target == "andy"
    assert check("orbit Bob", Parsed("orbit", target="pilot", dy=1.0), ["andy"])[0] is None


def test_ollama_gpu_warning(monkeypatch):
    import io
    import json
    import urllib.request

    def fake(vram):
        body = json.dumps({"models": [{"name": "qwen2.5:7b-instruct", "size": 100, "size_vram": vram}]})
        return lambda *a, **k: io.BytesIO(body.encode())

    c = OllamaClient()
    monkeypatch.setattr(urllib.request, "urlopen", fake(14))
    assert c.gpu_share() == 0.14 and "only 14% on the GPU" in c.gpu_warning()
    monkeypatch.setattr(urllib.request, "urlopen", fake(100))
    assert c.gpu_warning() is None
