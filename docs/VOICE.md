# Voice control + LLM tools (MCP)

```
push-to-talk mic → Whisper (speech→text) → grammar (tier 1) ──┐
                                          └→ local LLM (tier 2, JSON) ─┤→ safety arbiter → drone
MCP client (Claude Desktop / any agent) → MCP tools ──────────────────┘
```
The LLM **translates**; the **arbiter decides**. A "fly into the wall" request is translated faithfully and then refused by the arbiter, with a reason the pilot sees and the LLM can repeat.

## Voice phrases (tier 1: instant, no LLM)

| Say | Does |
|---|---|
| "take off" → "confirm" / "yes" / "yeah, do it" | Arm and take off. The confirmation must come within 6 s. "cancel" or "never mind" cancels. |
| "land", "land it", "come down", "touch down", "bring it down" | Land. A "land" anywhere in the sentence wins, unless it's negated ("don't land"). |
| "stop", "wait", "whoa whoa", "hang on", "hold your position", "stay right there" | Hold position |
| "**abort**", "emergency" | Land now. Always tier 1, never waits for the LLM. |
| "move/go/fly/head/slide/strafe left/right/forward/back [N]" | Move (default 0.5 m) |
| "up / climb / higher", "down / descend / lower" [N] | Climb or descend (default 0.3 m) |
| "a little left", "scoot a bit right", "slightly forward", "inch forward" | Small move (0.25 m) |
| "back up", "back off a little" | Back 0.5 m / 0.25 m |
| "turn/rotate/spin/look left/right [N degrees]", "turn 90 to the left", "clockwise 30" | Turn (default 45°, 20° for "a little") |
| "turn around", "do a one eighty" | Turn 180° |
| "follow me", "start following me", "come with me" | Follow the pilot |
| "follow Andy" | Follow **Andy only**: a bigger stranger in view is ignored |
| "go to Andy", "find Matt", "head over to Sam" | Go to an enrolled person |
| "orbit me", "circle around Andy", "circle me to the left" | Circle that person at 2 m, facing them (to the right unless you say left) |
| "stop following", "stop tracking" | Stop following |

**Numbers come in every spoken form:** "half a meter", "one and a half meters", "point five", "twenty five centimeters", "three quarters of a meter", "a couple of feet", "a foot", "like a foot", "90°". The grammar also strips fillers: "uh", "um", "can you please", "I want you to", "go ahead and", "about".

**Names are checked against the face gallery:**
- Whisper's "Andie", "Andi" or "Mat" becomes the enrolled `andy` or `matt`.
- Someone who isn't enrolled gets *"I don't know Bob. I know Andy, Matt, Sam."* instead of a full 360° search for nobody.
- Two near-identical names get *"Did you mean Mia or Mya?"*
- Descriptions ("follow the person in red") aren't supported yet. You get a clear answer instead of the drone following someone at random.

**One command per sentence:** "go up and turn left" gets *"One command at a time, please."* instead of doing half of it. The exception is a land anywhere in the sentence ("move left then land" lands), because landing is the safe choice.

**Whisper's silence hallucinations are ignored quietly.** On silence, Whisper sometimes outputs "Thank you." or "Thanks for watching!". These are dropped without calling the LLM.

Every reply says what was sent ("Moving left 0.5 m.", "Turning right 90°.") and shows in the dashboard's voice log.

Anything else goes to the **LLM tier** ("nudge yourself toward the couch on your left" → move left 0.25 m).
- Its output is constrained by a JSON schema and validated again. Malformed, unknown or absurd output = no command.
- The prompt gives it the same rules: one action, negations, vague distances, places aren't people, and the list of enrolled names.
- **Word checks** ([`guard.py`](../ground/voice/guard.py)) then compare the LLM's answer with the words actually said, and drop it (a miss: "say that again") when they disagree:
  - A negated sentence never becomes a movement.
  - A direction that was said must match the sign the LLM chose: left/right, up/down, forward/back, clockwise/counter-clockwise.
  - A number that was said must be the number used.
  - An axis nobody mentioned is zeroed (no surprise 0.3 m climb).
  - A named person must actually be in the sentence (Whisper spellings still pass).
  - A bare "stop" is a hold, not "stop following".
- An LLM "takeoff" still needs the spoken "confirm".

## How well it understands: the phrase set

[`ground/voice/eval_set.py`](../ground/voice/eval_set.py) holds 217 labelled phrasings, written the way Whisper transcribes speech. Each one is marked with the tier that should handle it:
- the grammar, instantly
- the LLM, for free-form phrasing

There are three outcomes:
- **ok**
- **missed:** no command. Annoying but safe, because you just say it again.
- **WRONG:** a different command from what was said. This must be 0.

```bash
python -m ground.voice.evaluate                                     # grammar alone (runs in the unit tests)
python -m ground.voice.evaluate --ollama http://localhost:11434     # grammar + LLM, as it flies
python -m ground.voice.evaluate --ollama ... --llm-only --failures  # the LLM on its own, with misses listed
```

| | Grammar-tier phrases | Wrong commands |
|---|---|---|
| Old grammar, before this work | 62.9 % (83 / 132) | **11**, e.g. "move to your right" → *go to a person named "Your Right"*, "come down a little" → land, "don't land" → land, "go to the kitchen" → *search for "The Kitchen"* |
| New grammar, phrases it was written against | 100 % (132 / 132) | 0 |
| New grammar, **held-out** phrases written afterwards, first run | 88.6 % (39 / 44) | 0 |
| Now (held-out misses fixed and added to the set) | 100 % (176 / 176) | 0 |

The 42 LLM-tier phrases are the 40-paraphrase test from the plan (task 4.3). The grammar alone now gets 16 of them and gets none wrong.

**First run on Pablo (qwen2.5:7b-instruct, 2026-12-10):**

| | LLM-tier phrases | All 224 | Wrong | LLM latency p50 / p95 |
|---|---|---|---|---|
| Grammar + LLM (as it flies) | 81.0 % (34 / 42) | **96.4 %** | 3 | 2.19 / 2.76 s |
| LLM on its own (`--llm-only`) | 78.6 % | 77.2 % | **36** | 2.21 / 3.29 s |

The LLM on its own is the reason the grammar goes first:
- **Mirror-image signs:** "turn left" → turn *right* 90°, and "turn left 90" did the same.
- **Wrong axes:** "go left one meter" → *back* 0.3 m. "go left" → forward *and* left.
- **Invented details:** "follow him" → follow Andy. "go to Andrew" → Andy. "nudge toward the couch on your left" → *right* 1 m and up 0.3 m.
- **Lost actions:** "go higher" / "descend" → hold.

**After that run:**
- **Word checks added** (above). Replayed against the LLM's actual answers (`tests/data/llm_replay_qwen25_7b.json`), they cut the LLM-alone mistakes on those phrases from 34 to 17. What's left is step sizes when no distance was said, and hold-vs-move, which the grammar handles.
- **As it flies (grammar first), 0 of the 50 replayed phrases are wrong.**
- **Grammar now also covers** "a quarter turn to the left", "toward the ceiling", "hover near Matt", "find where Andy is" and "you can stop now". **The prompt** now says it can climb, says a bare "stop" is a hold, and says a reply describing a movement must use that movement's action.

**Why 2.2 s:** `ollama ps` showed the model **86% on the CPU, 14% on the GPU**. The 3090's 24 GB was full: other llama.cpp servers held ~20 GB and a TTS server held 2.5 GB. A 7B model fully on the GPU answers in a fraction of a second. **For drone sessions, free about 8 GB** (the LLM ~5.4 GB, Whisper ~1 GB, Gazebo ~1 GB). `ground.app` and `ground.voice.evaluate` now print a warning when the model doesn't fit. The grammar answers ~80% of phrases instantly either way.

## Run voice

On **Pablo** (RTX 3090), once:
```bash
ollama pull qwen2.5:7b-instruct       # or qwen2.5:14b-instruct; both fit easily in 24 GB
```
On the **laptop**:
```bash
pip install -e ".[voice]"             # faster-whisper + sounddevice  (Linux: apt install libportaudio2)

python -m ground.voice.live --text                                   # type commands, dry run
python -m ground.voice.live --url tcp:127.0.0.1:5760 --ollama http://pablo:11434
python -m ground.voice.live --whisper small.en --device cpu ...       # Whisper on the laptop CPU
```
Press **Enter** to start talking, **Enter** to stop. Each command prints its tier, speech-to-text time and speech-end→sent latency (BUILD_GUIDE §12 metrics).

Whisper runs where `ground.voice.live` runs. On a laptop CPU use `small.en`. For `large-v3-turbo` on the 3090, run the voice CLI on Pablo with a mic there (or add a small transcription endpoint on Pablo later).

## Run the MCP server

```bash
pip install -e ".[mcp]"
python -m ground.mcp_server --url tcp:127.0.0.1:5760            # stdio
python -m ground.mcp_server --url tcp:127.0.0.1:5760 --http 8765 # streamable HTTP at /mcp
```
Claude Desktop (`claude_desktop_config.json`):
```json
{ "mcpServers": { "wavelock": {
    "command": "/path/to/wavelock/.venv/bin/python",
    "args": ["-m", "ground.mcp_server", "--url", "tcp:127.0.0.1:5760"] } } }
```

**Tools:** `move(forward_m, right_m, up_m)`, `turn(degrees)`, `hold()`, `land()`, `request_takeoff()`, `follow(target)`, `go_to_person(name)`, `orbit(target, direction)`, `stop_following()`, `status()`.
**Deliberately missing:** arm/disarm, raw velocity, raw MAVLink, parameters, failsafe settings. `request_takeoff` cannot take off by itself: it returns `next_step` telling the model to ask the pilot to confirm.

## Tested
- The phrase set above. The grammar must never be wrong and must handle every grammar-tier phrase; that runs in the unit tests.
- 74 voice tests (grammar phrases, confirmation window, abort fast path, LLM fallback, schema validation, Ollama over real HTTP against a fake server, unreachable LLM = no command) and 7 MCP tests (real in-process MCP client).
- **SITL (ArduPilot 4.7.3):** one flight driven by voice transcripts ("take off" → "confirm" → right 1 m → *refused* "fly forward five meters" → turn left 90°), then by an MCP client (status → *refused* 5 m move with the arbiter's reason → back 0.5 m → land).
- **Not tested here:** a real microphone, Whisper and Ollama inference (the build sandbox can't download models). First run on Pablo: `ollama pull`, then `--text` mode, then the mic.
