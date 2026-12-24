# The ground app: one process and a laptop dashboard

`python -m ground.app` runs everything on Pablo in a single process with **one** MAVLink connection:

- the PS controller
- the drone camera, with person boxes, follow, and "go to" (face gallery)
- voice: typed, from the laptop mic, or from a mic on Pablo
- gestures from a webcam on Pablo
- MCP for an LLM
- a dashboard you open on the laptop or a phone

```bash
# Gazebo / SITL
uv sync --extra vision --extra gamepad --extra voice --extra mcp
uv run python -m ground.app --url tcp:127.0.0.1:5760

# real drone over wfb-ng (MAVLink UDP 14550, H.265 video on UDP 5600)
uv run python -m ground.app --url udpin:0.0.0.0:14550 --codec h265 --pilot-takeoff
```

It prints the dashboard URL, which includes a token, for example `http://pablo:8080/?token=…`. Open it once. The token is then kept in a cookie and removed from the address bar, and it stays the same across restarts, so you can bookmark the page.

## Why one process

- **One port, one reader.** Only one program can read the drone's MAVLink on UDP 14550. Before this, each tool (gamepad, follow, voice, MCP) opened its own connection, so on the real drone only one of them could run at a time.
- **One arbiter, one priority lock.** The controller only really outranks voice, voice outranks gestures, and an LLM is refused while the pilot has control if they all go through the *same* station. Before this, every process had its own arbiter, and none of them knew about the others.
- **Thread-safe station.** One lock covers "arbiter decides → link sends", so two inputs can't interleave between a check and its action. Slow work runs after the lock is released, so it can't block anything:
  - The assisted takeoff takes 10–20 s.
  - Waiting for the follow loop to stop is also done outside the lock.
- **Land, abort and kill cancel a takeoff in progress.** The cancelled takeoff changes no flight mode afterwards, so the LAND stands. This was tested in SITL: land during the climb gives ALT_HOLD → LAND → disarmed, and never GUIDED.

## The dashboard

| Area | What it shows / does |
|---|---|
| Top bar | Link age, mode, armed, height, battery, flow ready, who holds control (priority lock), **hold-to-KILL** (0.6 s) |
| Video | The drone camera with person boxes, names, and follow state. There's a tab for the gesture webcam when `--gestures` is on. |
| Flight | **Take off** (click, then **Confirm** within 5 s), Hold (Space), Land (L), Abort, Follow / Stop, Go to *enrolled person*, **Orbit** (the person picked in "go to…", or you), nudges (0.5 m, 0.3 m up/down, 45° turns) |
| "Is this Andy?" | It pops up when a face only *might* be the person you asked for. It shows a photo of them, with **Yes** / **No** buttons (or say "yes" / "no"). The drone holds still until you answer, or for 15 s. |
| Voice | Type a command, or **hold to talk** into the laptop mic. The history shows what it heard, the reply, accepted or refused with the reason, and the latency. |
| Decisions | Every arbiter decision from every source, newest first, with the reason |
| Session log ↗ | Opens **/logs**: this session's report (height chart, commands by input, refusals, latency). Built from the same log file as `python -m ground.logview`. |
| System | Status of each component: camera, gamepad, voice, gestures, MCP. Also the last flight-controller messages. |

Every button is an ordinary `pilot_ui` command, so it goes through the same arbiter as the controller.

It works on a phone too: the layout stacks into one column.

### Laptop mic

Browsers only allow the microphone on **https** or **localhost**. Two easy ways:

```bash
# A) SSH tunnel from the laptop, then open http://localhost:8080/?token=...
ssh -L 8080:localhost:8080 pablo

# B) Tailscale HTTPS on Pablo, then open https://pablo.<your-tailnet>.ts.net/?token=...
sudo tailscale serve --bg 8080
```

Audio is sent as 16 kHz samples. Whisper on Pablo's 3090 transcribes it, and the result goes through the same voice grammar, LLM and confirm rules as `ground.voice.live`.

A spoken or typed takeoff still needs "confirm".

## Options

| Flag | Default | |
|---|---|---|
| `--url` | (required) | `tcp:127.0.0.1:5760` for SITL, `udpin:0.0.0.0:14550` for the drone |
| `--host`, `--http-port` | `0.0.0.0`, `8080` | Dashboard address |
| `--no-token` | | Only allowed with `--host 127.0.0.1` |
| `--codec`, `--video-port`, `--hfov` | `h264`, `5600`, 103 | `--codec h265` for the WiFiLink. Video can start after the app does: it keeps retrying. |
| `--no-wave` | | Turn off lock-on by raising a hand at the drone |
| `--goto NAME` | | **Options** on the pad goes to this person instead of following |
| `--no-video`, `--no-faces`, `--no-gamepad`, `--no-voice` | | Turn pieces off |
| `--whisper` | `large-v3-turbo` | `none` = typed commands only. The model loads in the background, so typing works at once. |
| `--mic` | off | A mic on Pablo: **hold Create** on the pad to talk |
| `--ollama URL` | | LLM for free-form phrasing (e.g. `http://localhost:11434`) |
| `--gestures CAMERA` | off | `auto` = Arducam, or a camera index/path on Pablo. `--gestures` with no value is `auto`. |
| `--mcp-port`, `--mcp-host` | `8765`, `127.0.0.1` | MCP over streamable HTTP, on the shared station. `0` = off. |
| `--pilot-takeoff` | off | No automatic takeoff. The pilot climbs in ALT_HOLD and then switches to GUIDED (use this for first hardware flights). |

Anything that's missing (controller, camera stream, mic, MediaPipe, Whisper) shows up as a status on the dashboard. It doesn't stop the app.

## Security

- **The dashboard can fly the drone, so it needs the token.**
  - The token is random, stored in `~/.config/wavelock/dashboard_token` (mode 600), and compared in constant time.
  - It's kept in an `HttpOnly; SameSite=Strict` cookie.
  - POSTs also need an `X-Wavelock: 1` header. A web page on another site can't send that header, so it can't trigger commands.
  - To revoke the token, delete the file and restart.
- **MCP has no authentication, so it binds to localhost.** Reach it from the laptop with `ssh -L 8765:localhost:8765 pablo`, then point the MCP client at `http://localhost:8765/mcp`.
- **If the app dies mid-flight, the drone lands.** Its ground heartbeat stops, and ArduPilot's GCS failsafe lands it within 3 s.

## The single-purpose tools still work

`ground.gamepad.live`, `ground.follow.live`, `ground.voice.live`, `ground.gesture.live` and `ground.mcp_server` (stdio) are still there for testing one thing at a time. Don't run them **alongside** the app against the real drone: they'd fight over UDP 14550.

## Tested

- **Unit tests (`tests/test_app.py`, fake drone):**
  - Token, cookie and CSRF checks.
  - Every button goes through the arbiter. Bad input gets a 400.
  - Takeoff needs the confirm click and doesn't block the request.
  - Land cancels a takeoff in progress.
  - Kill.
  - Follow, and land stopping it in under 0.5 s with no velocity sent afterwards.
  - Typed voice and resampled laptop-mic clips.
  - MJPEG video.
  - Gamepad inside the app, and push-to-talk.
  - MCP sharing the station: it's refused while the pilot has control.
  - 120 commands submitted from 4 threads at once.
- **SITL (`tests/sitl/test_app_flight.py`):** two flights through the HTTP API.
  - Land during takeoff cancels the takeoff.
  - Take off → nudge forward (moved 0.52 m) → typed "turn right 90 degrees" (turned 91°) → Follow button on a virtual person (holds 2 m) → a refused "go up 3 meters" shows up in the decision list → Land stops follow and lands.
