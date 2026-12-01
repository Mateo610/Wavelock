# Wavelock

**A sub-250 g, mostly 3D-printed indoor drone you fly with your hands and your voice — and that can find a specific person in a room and follow them.**

> Status: 🛠️ **Design complete, build in progress.** Frame CAD v0.4 is done and printable; parts are on order; ground software is being built in simulation first. Results and demo video will land here as they happen.

<p align="center">
  <img src="cad/out/preview_assembly_iso.png" width="48%" alt="Frame v0.4 assembly render">
  <img src="cad/out/preview_main_plate_top.png" width="48%" alt="Main plate v0.4, top view">
</p>

<!-- Replace with the demo GIF once we have flight footage -->
<!-- <p align="center"><img src="media/demo.gif" width="80%"></p> -->

---

## What it does

| Capability | How |
|---|---|
| ✋ **Gesture control** | Laptop webcam + MediaPipe Hands → takeoff, land, hold, move, turn |
| 🎙️ **Voice commands** | Push-to-talk → Whisper → grammar parser, with a local LLM for free-form phrasing ("scoot a bit to your left") |
| 🧑 **"Go to Andy"** | Enroll a person from a photo; the drone searches the room, recognizes them, approaches and orbits at a safe distance |
| 🚶 **Follow me / follow person X** | Person detection + tracking on the drone's HD video → velocity commands |
| 🤖 **LLM tools via MCP** | The drone is exposed as MCP tools (takeoff, move, follow, status…) — every call goes through the safety layer |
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
        VID[HD video in<br/>wfb-ng → GStreamer] --> F[Follow / Go-to<br/>YOLO + tracker + face match]
        G --> A{{Safety Arbiter}}
        V --> A
        MCP --> A
        F --> A
        A --> LINK[MAVLink link<br/>pymavlink]
    end
    RC[Radio — pilot override<br/>+ kill switch] -->|ELRS| FC
    LINK -->|MAVLink over ELRS| FC
    subgraph Drone["Drone (< 250 g)"]
        FC[ArduPilot<br/>H743 AIO] --- FLOW[Optical flow +<br/>rangefinder]
        CAM[OpenIPC HD camera/VTX] -->|5.8 GHz Wi-Fi| VID
    end
```

**Authority order:** radio pilot → ArduPilot failsafes → arbiter → gesture / voice / LLM / follow.
The drone runs only ArduPilot; everything "smart" runs on the ground and reaches the drone as a small set of bounded, rate-limited commands.

---

## Hardware

| Part | Pick |
|---|---|
| Flight controller + ESC | MicoAir743v2-AIO-35A (STM32H743, ArduPilot) |
| Receiver / radio | RadioMaster RP1 V2 (ELRS, MAVLink mode) · RadioMaster Pocket ELRS (built-in backpack) |
| Motors / props | T-Motor F1404 4600KV · Gemfan D76 5-blade ducted |
| Indoor positioning | MicoAir MTF-01 optical flow + ToF rangefinder, downward LED |
| Video | EMAX Wyvern Link OpenIPC (IMX415, 720p/1080p) → RTL8812AU + wfb-ng on the laptop |
| Battery | 3S 650 mAh |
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
├── firmware/params/     # ArduPilot parameter files (versioned)
├── sim/                 # ArduPilot SITL configs + scripted test scenarios
├── ground/              # ground software
│   ├── link/            # MAVLink wrapper (same code for SITL and the real drone)
│   ├── arbiter/         # safety core
│   ├── gesture/  voice/  follow/  mcp_server/  video/  ui/
├── tests/
└── media/               # demo clips, plots
```

---

## Getting started (simulation — no hardware needed)

1. Install ArduPilot SITL (Ubuntu): see [`docs/BUILD_GUIDE.md` §3](docs/BUILD_GUIDE.md#3-phase-b--simulation-sitl-with-no-gps).
2. Run the indoor (no-GPS, optical-flow) SITL config:
   ```bash
   sim_vehicle.py -v ArduCopter --console --map --add-param-file=sim/sitl_indoor.parm
   ```
3. Set up the ground stack:
   ```bash
   uv sync
   uv run pytest
   ```
*(Ground modules are being built now — this section will grow as they land.)*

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

---

## Safety & privacy

- **Pilot override always wins:** physical kill switch and mode switch on the radio, enforced by the flight controller — not by our software.
- **Indoor limits:** ≤ 0.5 m/s, ≤ 2 m altitude, safety box around the takeoff point, ≥ 1.5 m from people, ducted props.
- **Every failsafe lands** (radio loss, laptop loss, low battery, bad position estimate). No return-to-launch indoors.
- **Face data stays local:** reference photos and embeddings never leave our machines, are git-ignored, and can be deleted per person. Only people who agree get enrolled; everyone in published video has consented.
- Flown under FAA recreational rules (TRUST certificate; < 250 g).

---

## Roadmap

- [x] Architecture, parts, and safety design
- [x] Parametric frame v0.4 (analysis + fit checks)
- [ ] Test prints + measurements → frame v0.5
- [ ] SITL: link + arbiter + gesture + voice in simulation
- [ ] Assembly, bring-up, first hover, vibration tuning
- [ ] Gesture + voice on hardware
- [ ] Follow me / "go to Andy" on hardware
- [ ] Metrics, demo video, write-up
- [ ] Drone #2: outdoor long-range FPV

---

## Authors

- **Matt Kraus** — [@Mateo610](https://github.com/Mateo610)
- **_Partner name_** — _GitHub handle_

Built together; credit shared equally.

## License

[MIT](LICENSE)
