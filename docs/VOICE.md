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
| "take off" → "confirm" | Arm + take off (confirmation must come within 6 s; "cancel" cancels) |
| "land", "come down" | Land |
| "stop", "hold", "hover" | Hold position |
| "**abort**", "emergency" | Land now. Always tier 1, never waits for the LLM |
| "move/go/fly left/right/forward/back [N meters/cm/feet]" | Move (default 0.5 m) |
| "up/climb", "down/descend" [N] | Climb / descend (default 0.3 m) |
| "a little left", "scoot a bit right", "back up" | Small moves (0.25 m) / back 0.5 m |
| "turn left/right [N degrees]", "turn around" | Yaw (default 45°) / 180° |
| "follow me", "follow the person in red" | Start follow mode (behavior lands with the follow module) |
| "go to Andy" | Go to an enrolled person |
| "stop following" | Stop following |

Anything else goes to the **LLM tier** ("nudge yourself toward the couch on your left" → move left 0.25 m). Its output is constrained by a JSON schema and validated again; malformed, unknown or absurd output = no command. An LLM "takeoff" still needs the spoken "confirm".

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

**Tools:** `move(forward_m, right_m, up_m)`, `turn(degrees)`, `hold()`, `land()`, `request_takeoff()`, `follow(target)`, `go_to_person(name)`, `stop_following()`, `status()`.
**Deliberately missing:** arm/disarm, raw velocity, raw MAVLink, parameters, failsafe settings. `request_takeoff` cannot take off by itself: it returns `next_step` telling the model to ask the pilot to confirm.

## Tested
- 51 voice tests (grammar phrases, confirmation window, abort fast path, LLM fallback, schema validation, Ollama over real HTTP against a fake server, unreachable LLM = no command) and 7 MCP tests (real in-process MCP client).
- **SITL (ArduPilot 4.7.3):** one flight driven by voice transcripts ("take off" → "confirm" → right 1 m → *refused* "fly forward five meters" → turn left 90°), then by an MCP client (status → *refused* 5 m move with the arbiter's reason → back 0.5 m → land).
- **Not tested here:** a real microphone, Whisper and Ollama inference (the build sandbox can't download models). First run on Pablo: `ollama pull`, then `--text` mode, then the mic.
