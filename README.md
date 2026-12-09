# Wavelock

[![CI](https://github.com/Mateo610/Wavelock/actions/workflows/ci.yml/badge.svg)](https://github.com/Mateo610/Wavelock/actions/workflows/ci.yml)
[![SITL flights](https://github.com/Mateo610/Wavelock/actions/workflows/sitl.yml/badge.svg)](https://github.com/Mateo610/Wavelock/actions/workflows/sitl.yml)

**A sub-250 g, mostly 3D-printed indoor drone you fly with your hands and your voice — and that can find a specific person in a room and follow them.**

> Status: 🛠️ **Design complete, build in progress.** Frame CAD v0.5 is done and printable; parts are on order; ground software is being built in simulation first. Results and demo video will land here as they happen.

<p align="center">
  <img src="cad/out/preview_assembly_iso.png" width="48%" alt="Frame v0.5 assembly render">
  <img src="cad/out/preview_main_plate_top.png" width="48%" alt="Main plate v0.5, top view">
</p>

<!-- Replace with the demo GIF once we have flight footage -->
<!-- <p align="center"><img src="media/demo.gif" width="80%"></p> -->

---

## What it does

| Capability | How |
|---|---|
| ✋ **Gesture control** | Laptop webcam + MediaPipe Hands → takeoff, land, hold, move, turn — [gesture guide](docs/GESTURES.md) |
| 🎙️ **Voice commands** | Push-to-talk → Whisper → grammar parser, with a local LLM for free-form phrasing ("scoot a bit to your left"). See the [voice guide](docs/VOICE.md) |
| 🧑 **"Go to Andy"** | Enroll a person from a photo; the drone searches the room, recognizes them, approaches and orbits at a safe distance |
| 🚶 **Follow me / follow person X** | Person detection + tracking on the drone's HD video → velocity commands |
| 🤖 **LLM tools via MCP** | The drone is exposed as MCP tools (move, turn, land, follow, status…). Every call goes through the safety layer, and an LLM can't confirm its own takeoff |
| 🛡️ **Safety arbiter** | Whitelist, speed/step limits, indoor safety box, flow-quality gate, confidence thresholds; the radio kill switch always wins |
| 🏠 **GPS-free indoor hover** | Optical flow + rangefinder (ArduPilot EKF3) — works in ordinary homes, not just on a mat |

**The demo moment we're building toward:** ask the LLM to "fly into the wall" and watch it refuse, with a reason, on camera.

---

## Architecture

```mermaid
flowchart LR
    subgraph Ground["Ground (laptop + home server)"]
        W[Webcam] --> G[Gesture<br/>MediaPipe]
        M[Mic / push-to-talk] --> V[Voice<br/>Whisper + parser + local LLM]
        L[LLM client] --> MCP[MCP server]
        VID[HD video in<br/>wfb-ng → RTP] --> F[Follow / Go-to<br/>person detector + tracker + face match]
        G --> A{{Safety Arbiter}}
        V --> A
        MCP --> A
        F --> A
        A --> LINK[MAVLink link<br/>pymavlink]
    end
    PAD[PS4/PS5 gamepad<br/>manual + kill] --> LINK
    LINK -->|MAVLink over wfb-ng,<br/>same link as video| FC
    subgraph Drone["Drone (< 250 g)"]
        FC[ArduPilot<br/>H743 AIO] --- FLOW[Optical flow +<br/>rangefinder]
        CAM[OpenIPC HD camera/VTX] -->|5.8 GHz Wi-Fi| VID
    end
```

**Authority order:** gamepad kill / pilot → ArduPilot failsafes → arbiter → gesture / voice / LLM / follow.
The drone runs only ArduPilot; everything "smart" runs on the ground and reaches the drone as a small set of bounded, rate-limited commands.

---

## Hardware

| Part | Pick |
|---|---|
| Flight controller + ESC | MicoAir743v2-AIO-35A (STM32H743, ArduPilot) |
| Command link / manual control | No RC receiver: MAVLink over the WiFiLink's wfb-ng link · PS4/PS5 gamepad on the ground station |
| Motors / props | Lumenier ZIP V2 1404 4600KV · HQProp T76 tri-blade (Gemfan D76 5-blade to compare), 76 mm ducted |
| Indoor positioning | MicoAir MTF-01 optical flow + ToF rangefinder, downward LED |
| Video | RunCam WiFiLink 2, OpenIPC (IMX415, 720p/1080p, ~30 g) → RTL8812AU + wfb-ng on Pablo ([radio setup](docs/RADIO.md)) |
| Battery | Tattu R-Line 3S 550 mAh (46 g) |
| Frame | Custom parametric design — PETG-CF plate with ribbed arms + closed perimeter ring, TPU ducts |

**Estimated takeoff weight: ~223 g** (under the 250 g FAA registration threshold). Full parts list with prices: [`docs/PROJECT.md`](docs/PROJECT.md#9-parts-list-prices-checked-2026-11-30-verify-at-checkout).

---

## The frame (parametric CAD)

The frame is **code**, not a downloaded STL: [`cad/drone_frame.py`](cad/drone_frame.py) (CadQuery) generates every part from named parameters, then runs an **arm stiffness analysis**, a **center-of-gravity solve** that positions the battery, and **14 automatic fit checks** on every build.

| Version | Change | Arm first bending mode |
|---|---|---|
| v0.1 | First layout | ~110 Hz |
| v0.2 | Ribbed, tapered arms; fit fixes (camera vs FC, flow mount vs screws) | ~500 Hz |
| v0.3 | CG solve + battery stop; deck trimmed clear of props; wire routing | ~500 Hz |
| v0.4 | 3 mm plate, closed perimeter ring, stiffer duct lips | ~440 Hz (cantilever only; ring adds more) |

```bash
pip install cadquery trimesh matplotlib
python cad/drone_frame.py   # STLs/STEPs + report.json (analysis + checks)
python cad/render.py        # preview images
```
Print settings, print order and the assembly hardware list: [`cad/README.md`](cad/README.md). Full history: [`cad/CHANGELOG.md`](cad/CHANGELOG.md).

---

## Repository layout

```
├── cad/                 # parametric frame: script, STL/STEP outputs, report, previews
├── docs/
│   ├── PROJECT.md       # goals, decisions, parts list, task breakdown
│   ├── BUILD_GUIDE.md   # step-by-step build, firmware, params, tests, safety
│   └── decisions/       # short records of design decisions
├── firmware/params/     # wavelock_real.parm (real drone, checked vs 4.7.3) + check_params.py
├── ground/radio/        # Pablo ground radio: RTL8812AU driver + wfb-ng setup (docs/RADIO.md)
├── sim/                 # ArduPilot SITL configs; sim/gazebo/ = 3D room with people + drone camera
├── ground/              # ground software
│   ├── link/            # MAVLink wrapper (same code for SITL and the real drone)
│   ├── arbiter/         # safety core
│   ├── app/             # the single ground process + laptop dashboard (docs/APP.md)
│   ├── gesture/  voice/  follow/  faces/  gamepad/  mcp_server/  video/
├── tests/               # unit tests; tests/sitl/ = end-to-end flights (run_all.sh)
├── .github/workflows/   # CI (lint + unit, every push) and SITL flights (ArduPilot built + cached)
└── media/               # demo clips, plots
```

---

## Getting started (simulation — no hardware needed)

1. Build ArduPilot SITL once (Ubuntu; ~10 min):
   ```bash
   git clone --depth 1 --branch Copter-4.7.3 --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot.git ~/ardupilot
   cd ~/ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y && . ~/.profile
   ./waf configure --board sitl && ./waf copter
   ```
2. Install the ground stack and run the unit tests:
   ```bash
   uv sync --extra dev        # or: pip install -e ".[dev]"
   uv run pytest              # 358 unit tests (arbiter, station, app + dashboard, gestures, voice, MCP, gamepad, follow, faces, video, link, params)
   ```
3. Start the indoor (no-GPS, optical-flow) simulator and fly the demo:
   ```bash
   ARDUPILOT=~/ardupilot sim/run_sitl.sh &          # MAVLink on tcp:127.0.0.1:5760
   uv run python -m ground.cli --url tcp:127.0.0.1:5760
   ```
   Takeoff → 0.5 m square on "voice" commands → the arbiter refusing a 5 m dash, a ceiling breach and a low-confidence gesture → land.

   **Or run everything at once** — one process, one MAVLink connection, a dashboard on the laptop/phone ([ground app guide](docs/APP.md)):
   ```bash
   uv sync --extra vision --extra gamepad --extra voice --extra mcp
   uv run python -m ground.app --url tcp:127.0.0.1:5760      # prints http://pablo:8080/?token=...
   ```
   The single-purpose tools below test one input at a time:
   Fly it with gestures instead (scripted hands, no webcam needed):
   ```bash
   uv run python -m ground.gesture.replay --demo --url tcp:127.0.0.1:5760
   ```
   With a webcam: `uv sync --extra vision` then `uv run python -m ground.gesture.live --url tcp:127.0.0.1:5760` ([gesture guide](docs/GESTURES.md)).
   By voice (type instead of speaking with `--text`) or through MCP ([voice + MCP guide](docs/VOICE.md)):
   ```bash
   uv run python -m ground.voice.live --text --url tcp:127.0.0.1:5760
   uv run python -m ground.mcp_server --url tcp:127.0.0.1:5760
   ```
   With a PS4/PS5 controller (manual LOITER flying + L1+R1 kill; [gamepad guide](docs/GAMEPAD.md)):
   ```bash
   uv sync --extra gamepad && uv run python -m ground.gamepad.live --url tcp:127.0.0.1:5760
   ```
   Follow a person on the Gazebo camera (Options on the pad toggles it; [follow guide](docs/FOLLOW.md)):
   ```bash
   uv sync --extra vision && uv run python -m ground.follow.live --url tcp:127.0.0.1:5760
   ```
   Enrol someone for "go to Andy" ([face gallery](docs/FACES.md); consent required, only embeddings are stored):
   ```bash
   uv run python -m ground.faces enroll andy photos/andy*.jpg --consent && uv run python -m ground.faces webcam
   ```
4. Run the 26 end-to-end SITL flights (takeoff, box moves, refusals, follow clamping, laptop-loss failsafe, gesture flight, voice→MCP flight, 7 gamepad flights incl. kill and "Pablo dies mid-stick", 9 closed-loop follow flights on a virtual camera incl. someone walking between, a bookshelf, flying up to read faces, raise-a-hand lock-on and orbits, 2 flights through the dashboard API incl. land cancelling a takeoff, and the Gazebo-JSON rangefinder check). Each file gets a fresh SITL:
   ```bash
   make sitl                  # = ARDUPILOT=~/ardupilot tests/sitl/run_all.sh  (one file: tests/sitl/run_all.sh follow)
   ```
   GitHub Actions runs the unit tests on every push ([CI](.github/workflows/ci.yml)) and all the SITL flights on pushes to `main` that touch flight code, plus weekly ([SITL flights](.github/workflows/sitl.yml): builds ArduPilot 4.7.3 with our patch once and caches it, then flies 9 parallel jobs in about 5 minutes). `make check` runs the same lint and unit tests locally. `pre-commit install` runs ruff on every commit.

   **Session report:** every decision and the drone's height, mode and battery go into `logs/decisions.jsonl`. `uv run python -m ground.logview` turns that into one HTML page per session: a height chart, every command by input with accepted or refused, the most common refusals, and input-to-drone latency. The dashboard shows it at **/logs**.

5. **3D sim (Gazebo):** a living room with walking people and a forward camera streaming on UDP 5600, running natively on Ubuntu with no Docker. Remote from a Mac over Tailscale + VS Code Remote-SSH + NoMachine. See [`sim/gazebo/README.md`](sim/gazebo/README.md).
   ```bash
   bash sim/gazebo/setup_pablo.sh && bash sim/gazebo/run_gazebo_sitl.sh
   ```

Why takeoff climbs in ALT_HOLD first: [`docs/decisions/0001-flow-only-takeoff.md`](docs/decisions/0001-flow-only-takeoff.md).

---

## Results

| Metric | Target | Measured |
|---|---|---|
| Takeoff weight | < 250 g | _TBD_ |
| Hover drift (60 s, flow) | < 30 cm | _TBD_ |
| Gesture → motion latency | p50 < 400 ms | _TBD_ |
| Voice → motion latency | < 1.0 s (core), < 1.5 s (LLM) | _TBD_ |
| Gesture accuracy | ≥ 90 % | _TBD_ |
| Face-match accuracy vs distance | report curve | _TBD_ |
| Wrong-person approaches | 0 | _TBD_ |
| Homes / floor types tested | 5+ | _TBD_ |

Test protocols: [`docs/BUILD_GUIDE.md` §12](docs/BUILD_GUIDE.md#12-phase-k--test-protocols--metrics).

**Simulation so far** (ArduPilot SITL, scored on ground truth; hardware numbers replace these):

| Test | Result |
|---|---|
| Follow a person walking sideways (hold 2.0 m) | median **2.09 m** (1.79–2.34), person within **4.5°** of centre |
| "Go to Andy" with someone else in view | searched, skipped the wrong person, arrived **2.16 m** away, facing him |
| Pablo dies while the stick is held full forward | ArduPilot lands by itself after **~1.1 m** of drift |
| Lost target | braked to **0.02 m/s** and held |
| Someone walks between the drone and Andy | stayed on Andy (clothes keep the track from swapping) |
| Andy hides behind a bookshelf for ~4 s | re-identified by his clothes, same track, didn't switch to Sam |
| "Go to Andy", faces readable only within 2.3 m | flew up to Sam → "that's Sam" → found Andy → arrived **2.10 m** away |
| Two people in view, one raises a hand | locked onto that person, held **2.10 m** |
| Orbit, big room | full **360°** at **1.97–2.24 m**; in the normal ±2 m box it sweeps back at the edge (max **1.99 m**) |
| Land pressed during the takeoff climb | takeoff cancelled: ALT_HOLD → LAND → disarmed, never GUIDED |

---

## Safety & privacy

- **One station, one arbiter:** the ground app runs every input in one process against one thread-safe station, so priorities hold across inputs; land/abort/kill cancel a takeoff in progress. The dashboard needs a token, and MCP stays on localhost.
- **Pilot override always wins:** the PS controller's L1+R1 kill, plus hold, land and manual sticks, outrank every gesture, voice, LLM and follow command. If Pablo or the link dies, ArduPilot itself lands within 3 s (no RC receiver, so this is the failsafe that matters, and it's SITL-tested at full stick).
- **Indoor limits:** ≤ 0.5 m/s, ≤ 2 m altitude, safety box around the takeoff point, ≥ 1.5 m from people, ducted props.
- **Every failsafe lands** (link loss, ground-station loss, low battery, bad position estimate). No return-to-launch indoors.
- **Unsure? Ask, don't approach:** a face that only *might* be the person makes the drone hold and ask the pilot; no answer = no. Clothing signatures used for re-ID live in memory for the session only.
- **Face data stays local:** photos are read once and never stored; only embeddings are kept (`~/.local/share/wavelock/faces`, outside the repo), and `python -m ground.faces delete <name>` forgets a person. `enroll` refuses to run without `--consent`; everyone in published video has consented.
- Flown under FAA recreational rules (TRUST certificate; < 250 g).

---

## Roadmap

- [x] Architecture, parts, and safety design
- [x] Parametric frame v0.5 (analysis + fit checks)
- [ ] Test prints + measurements → frame v0.5
- [x] SITL: MAVLink link + safety arbiter, 5 end-to-end scenarios passing (ArduPilot 4.7.3)
- [x] Gesture control: classifier + engine, full gesture flight in SITL
- [ ] Gesture control with a real webcam (record sessions → regression tests)
- [x] Voice (grammar + LLM tier) and MCP tools, flown in SITL
- [x] Voice phrase set (217 phrasings, 0 wrong) + number words, Whisper name spellings, one-command-at-a-time
- [ ] Voice with a real mic + Whisper/Ollama on Pablo (`python -m ground.voice.evaluate --ollama ...`)
- [x] Single ground process + laptop dashboard (video, controls, voice, decision log), flown in SITL
- [ ] Assembly, bring-up, first hover, vibration tuning
- [ ] Gesture + voice on hardware
- [x] Re-ID by clothes, crossings, occlusion, "Is this Andy?", fly up to read faces, land after lost (SITL)
- [x] CI: lint + unit tests on every push; SITL flights on main + weekly; session report (`ground.logview`, dashboard /logs)
- [x] Raise-a-hand lock-on (drone camera) and orbit / arc shot (SITL)
- [ ] Follow me / "go to Andy" on hardware
- [ ] Metrics, demo video, write-up
- [ ] Drone #2: outdoor long-range FPV

---

## Authors

- **Matt Kraus** — [@Mateo610](https://github.com/Mateo610)
- **Anthony Dayoub** —[@AnthonyDayoub](https://github.com/AnthonyDayoub)

## License

[MIT](LICENSE)
