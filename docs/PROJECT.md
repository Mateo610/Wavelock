# Project: Gesture + Voice Controlled Indoor Drone

> **Status:** Ordering (v1.5, no RC receiver) · **Owners:** Matt + Partner · **Last updated:** 2026-12-04
> **One-liner:** A sub-250g, mostly 3D-printed indoor drone that holds its position without GPS and takes hand-gesture and voice commands through a safety-checked command layer (optionally an LLM via MCP), developed simulation-first.

---

## 1. Goals

| Goal | Why it matters |
|---|---|
| Portfolio piece (GitHub, LinkedIn, resume) | Shows embedded work, autonomy, CV/ML and systems design in one project |
| Hand-gesture control | The main thing people will notice in the demo video |
| Voice commands (natural language → safe drone actions) | Sets it apart from other builds: an LLM that *can't* make the drone do something unsafe |
| Camera onboard | Live view on the laptop; later it can feed computer vision (follow-me, etc.) |
| Indoor-first, reasonably quiet | Most flying happens inside; ducts + larger, slower props |
| Designed and printed in-house | Frame, ducts and mounts are our own CAD, so it's a real build, not a kit |

**Not goals (for v1):** speed, long range, goggles, racing, onboard companion computer.

## 2. Hard constraints

- **Takeoff weight < 250g** (including battery). Keeps us out of FAA registration and Remote ID.
- **Budget ~$620–660 total** for everything (see §9), split between us
- **Indoor position hold without GPS**, so we need optical flow + a rangefinder
- **Human override always wins**: radio kill switch and mode switch, enforced on the flight controller, not in our software

## 3. System architecture

```
┌──────────────────────── GROUND ────────────────────────┐        ┌────────── DRONE (<250g) ──────────┐
│                                                         │        │                                   │
│  Webcam ──► Gesture node (MediaPipe Hands)──┐           │        │  ArduPilot Copter (H743 AIO)      │
│                                             ▼           │        │   ├─ EKF3: optical flow + rangefinder│
│  Phone/mic ─► Voice node (Whisper) ─► Intent parser ─►  │        │   ├─ Modes: STABILIZE / ALT_HOLD / │
│                         (LLM + tool schema / MCP)       │        │   │         LOITER / GUIDED / LAND  │
│                                             ▼           │ MAVLink│   └─ Failsafes (link loss, battery)│
│                                   Command Arbiter ──────┼───────►│  MTF-01 flow + ToF sensor (UART)  │
│                          (whitelist, geofence, rate     │  over  │  OpenIPC cam+VTX (WiFiLink)┐      │
│                           limits, priority, heartbeat)  │ wfb-ng │   └─ UART ↔ FC (MAVLink)    │      │
│                                             ▲           │        │                             │      │
│  PS4/PS5 gamepad (manual + KILL) ───────────┤           │        └─────────────────────────────┼──────┘
│  Laptop UI: video, telemetry, command log ──┘           │                                      │ 5.8GHz Wi-Fi
│      ▲                                                  │      video down + MAVLink both ways  │
│      └──── RTL8812AU USB Wi-Fi + wfb-ng (on Pablo) ◄───┼──────────────────────────────────────┘
└─────────────────────────────────────────────────────────┘
```

**Key idea:** the drone itself only runs ArduPilot, and it has **no RC receiver**: one 5.8GHz link (the WiFiLink's wfb-ng) carries video down and MAVLink both ways. Manual flying is a PS4/PS5 gamepad on Pablo, sent as MAVLink RC overrides through the same arbiter path; it also has a kill button. If that link drops for 3s, ArduPilot lands on its own. Everything smart runs on the ground (laptop; heavy models on Pablo/workstation). The drone only ever receives a small set of checked, rate-limited MAVLink commands in GUIDED mode.

### Command flow
1. **Input:** a gesture or voice command comes in
2. **Intent:** converted to a structured command, e.g. `{"action":"move","dx":0.5,"dy":0,"dz":0}`
3. **Arbiter:** checks against the whitelist, geofence box, max step size, max speed, cooldown and current flight mode. If it fails, it's rejected and logged.
4. **MAVLink:** `SET_POSITION_TARGET_LOCAL_NED` / `COMMAND_LONG` (takeoff, land, yaw) via pymavlink
5. **Watchdog:** if no ground heartbeat for N ms, the drone holds position and then lands

### Command set (v1)
| Command | Gesture (proposed) | Voice example |
|---|---|---|
| Arm + takeoff (to 1.0m) | Two-hand open palms held for 2s | "take off" |
| Land | Fist held for 1s | "land" / "come down" |
| Hold / stop | Flat palm toward camera | "stop" / "hold" |
| Move L/R/Fwd/Back (0.25–1.0m) | Point + swipe direction | "move left one meter" |
| Up / down | Palm up / palm down raise/lower | "go up a little" |
| Yaw | Index finger circle | "turn around" / "face me" |
| Follow me | One hand above the head for 1.5 s, seen by the drone camera (was: hands to chest; too small at 2–4 m) | "follow me" |
| Follow person X | Point at person | "follow the person in red" / "follow her" |
| Stop following | Flat palm (hold) | "stop following" |
| Go to / orbit a named person | — | "go to Andy" / "circle Andy" (identity from a reference photo) |
| **Emergency** | gamepad kill button / keyboard | "abort" → land now |

Arming always needs a confirmation step. Disarming in flight (motor kill) is **gamepad/keyboard only**, never gesture or voice.

## 4. Hardware design

### 4.1 Airframe (designed and printed by us)
- **Class:** 3" ducted whoop, 3S
- **Frame body:** **PETG-CF** for v1 (no filament drying, cheaper, fast iteration); PA-CF as the v2 upgrade if v1 is too flexible or heavy. Printed on the Elegoo Centauri Carbon 2 (hardened nozzle, enclosed)
- **Main plate + top deck:** PETG-CF
- **Ducts/bumpers, camera mount, flow-sensor mount, battery pad:** **TPU 72D** (survives wall hits, soaks up vibration)
- **Vibration plan:** soft-mount the flight controller (rubber grommets), short thick arms, ArduPilot harmonic notch filter. Log vibration before and after (good writeup content).
- **CAD:** parametric CadQuery script `cad/drone_frame.py` (v0.5; outputs STL/STEP + a weight/CG/stiffness report). Values marked `MEASURE` (motor bolt pattern, battery size, stack height, prop-plane height) get updated from the real parts before the final print. Onshape stays available for hand edits.
- **Version plan:** v1 printed → v2 tuned print → (optional) v3 carbon plate cut by a service from our CAD

### 4.2 Electronics
| Function | Candidate | Notes |
|---|---|---|
| Flight controller + ESC (AIO) | **MicoAir743v2-AIO-35A** | STM32H743 (480MHz, **2MB flash**), dual IMU, baro, 35A 2–6S Bluejay ESC, 7 UARTs, onboard OSD chip (unused with digital; OSD via MAVLink/MSP to the VTX), microSD logging, 25.5×25.5 mount, ~10g. Full ArduPilot feature set + Lua scripting. Reusable model for Drone #2 |
| Optical flow + rangefinder | **MicoAir MTF-01** | 4.5g, PMW3901 flow + ToF (0.02–8m), MAVLink to ArduPilot, needs >60 lux light, works from 8cm |
| Motors | **Lumenier ZIP V2 1404 4600KV** (3S), ordered | 8.3g, 9×9 M2, 1.5mm shaft, T-mount. Better low-throttle control and cooler hover than 1303.5 |
| Props | **HQProp T76MMX3 V2** tri-blade (start) + **Gemfan D76** 5-blade (compare), both 76mm 1.5mm T-mount | Ducts are drawn around 76mm. D76 is sized for 1408–1606 motors, so it may run 1404s hot; tri-blade is lighter (1.65g) |
| Command link | **MAVLink over the WiFiLink's wfb-ng link** (FC SERIAL2 = HD VTX port ↔ WiFiLink) | No RC receiver. ⚠️ Bench-test bidirectional MAVLink before first flight ([RADIO.md](RADIO.md)) |
| Manual control | **PS4/PS5 controller on Pablo** (USB or Bluetooth) | Sent as MAVLink RC overrides of all four sticks; kill button. Already owned |
| Camera + VTX (digital) | **RunCam WiFiLink 2, OpenIPC** (IMX415, 160°), ordered; replaced the hard-to-find EMAX Wyvern Link | ~40 ms latency, 9–22 V, powered from the FC's 12 V HD VTX port, 25.5×25.5 mount, ~30 g with fan, 17 mm tall (24 with fan). Separate micro camera on a cable. Run at low TX power indoors |
| Ground radio | **RTL8812AU** (included in the WiFiLink bundle), plugged into **Pablo** | Linux only: patched driver + **wfb-ng** (`ground/radio/setup_pablo_radio.sh`). Video → RTP/UDP 5600 → `ground/video`; MAVLink ↔ `ground/link` |
| Downward LED | Small 5V white LED/COB (~1g) next to the MTF-01 | Keeps flow working in dim rooms. v1: always on from the FC 5V pad; later switchable via an FC GPIO + tiny MOSFET module. No perfboard needed |
| Battery | **Tattu R-Line 3S 550mAh 95C XT30** (×4), ordered | 46 g, 69×19×22 mm. Low sag keeps the WiFiLink above 9 V |
| Charger | **ToolkitRC U3** (2–3S, USB-C PD, balance-lead charging) | One pack at a time, ~1 h each. Needs a ≥30 W USB-C PD charger. Charge in a LiPo-safe bag |

### 4.3 Weight budget (target ≤ 230g, leaving 20g margin; parts as ordered)
| Item | Est. (g) |
|---|---|
| Printed frame + ducts + canopy | 50–60 |
| Motors ×4 (Lumenier ZIP V2 1404, 8.3g ea) | 33 |
| Props ×4 (HQ T76 tri-blade) | 7 |
| AIO FC/ESC (MicoAir743v2) | 10 |
| RunCam WiFiLink 2 (board, fan, camera, antennas) | 30 |
| MTF-01 | 4.5 |
| Wiring, screws, grommets, strap | 10 |
| Battery 3S 550 (Tattu R-Line) | 46 |
| **Total (CAD with ordered-part specs: ~205g; first printed plate was +6g)** | **~205–211g** |

*Weigh every part on a gram scale as it arrives; keep a live table in the repo.*

## 5. Software design

### 5.1 Repo layout (proposed)
```
drone/
├── README.md               # demo GIF, architecture, results
├── docs/                   # this file, build log, tuning notes, ADRs
├── cad/                    # Fusion/Onshape exports, STLs, print settings
├── firmware/               # ArduPilot param files (.param), custom build notes
├── sim/                    # SITL + Gazebo launch, world files, test scenarios
├── ground/
│   ├── follow/             # person detection, tracking, re-ID, follow controller
│   ├── gesture/            # MediaPipe → gesture classifier
│   ├── voice/              # mic capture, Whisper, intent parsing
│   ├── arbiter/            # safety checks, priority, rate limits
│   ├── link/               # pymavlink wrapper (SITL or real drone)
│   ├── mcp_server/         # LLM-facing tools: takeoff, move, yaw, land, status
│   └── ui/                 # video + telemetry + command log dashboard
├── tests/                  # unit + SITL integration tests (CI)
└── media/                  # demo clips, plots
```

### 5.2 Stack
- **Language:** Python (pymavlink or MAVSDK-Python) for the ground side
- **Simulation:** ArduPilot SITL (+ Gazebo for camera/visuals). The same `link/` code talks to SITL and to the real drone; only the connection string changes.
- **Gesture:** MediaPipe Hands → landmark features → rule-based classifier first, small trained classifier later if needed. Debounce + hold-time to avoid false triggers.
- **Voice:** **laptop mic, push-to-talk** (spacebar; no wake word for v1) → faster-whisper (Pablo/workstation GPU) → intent parser
  - Tier 1: grammar/regex for core commands (fast, predictable)
  - Tier 2: local LLM with a strict JSON tool schema for free-form phrasing ("scoot a bit to your left")
- **MCP server:** exposes the drone as tools (`takeoff`, `move`, `yaw`, `land`, `get_status`). Every tool call still goes through the arbiter.
- **Follow mode (v1.5):** person detection + tracking on the drone's digital (OpenIPC) video at the laptop (YOLO person detector + ByteTrack/DeepSORT IDs; MediaPipe/face or clothing-color features to re-identify the chosen person). Target box → PID on yaw (keep centered), forward/back (keep box size = distance), altitude hold from rangefinder → velocity commands (`SET_POSITION_TARGET_LOCAL_NED` velocity mask) at 10–20 Hz through the arbiter (max 0.5 m/s indoors, stop if target lost > 1s).
- **"Follow me" vs "follow person X":** same pipeline; only the target selection differs (operator identified by gesture/lock-on vs a chosen track ID from voice description or pointing)
- **Telemetry/UI:** live video, attitude/position, battery, command log with accepted/rejected + reason

### 5.3 ArduPilot configuration notes
- EKF3 sources: optical flow for horizontal velocity, rangefinder for height (`EK3_SRC1_*`)
- No GPS means **the EKF origin must be set manually** (e.g., `SET_GPS_GLOBAL_ORIGIN` from the ground station) before GUIDED commands work
- MTF-01: MAVLink protocol on its UART, `FLOW_TYPE=5`, `RNGFND1_TYPE=10`, downward orientation. **Check `FLOW_ORIENT_YAW` first.** If it's wrong, position hold fights itself and the drone can fly away.
- Starting EKF params: `EK3_SRC1_POSXY=0`, `EK3_SRC1_VELXY=5` (flow), `EK3_SRC1_POSZ=2` (rangefinder; compare with baro=1 + `EK3_RNG_USE_HGT` if flying over furniture makes the height reading jump)
- Ground script sends `SET_GPS_GLOBAL_ORIGIN` (dummy lat/lon) automatically on the first heartbeat
- Failsafes: no RC receiver, so `FS_THR_ENABLE=0`; **GCS failsafe is the main one** (`FS_GCS_ENABLE=5` → land, `FS_GCS_TIMEOUT=3`) so a Pablo crash or link drop lands the drone. `FS_OPTIONS=0`: it lands in *every* mode (there are no sticks to fall back on). Low battery → LAND, EKF failsafe → LAND. `LAND_REPOSITION=0` and every RC override sends all four sticks (unset channels read as garbage with no receiver; verified in SITL).
- Fence: ArduPilot's circular fence has a 30m minimum radius, which is useless indoors. **The arbiter's box is the main boundary**; ArduPilot's `FENCE_ALT_MAX` (2.0–2.5m) is the backup ceiling.
- WiFiLink telemetry UART ↔ FC SERIAL2 (the HD VTX connector): `SERIAL2_PROTOCOL 2` (MAVLink2), `SERIAL2_BAUD 115` to match the WiFiLink's telemetry setting. wfb-ng carries it to Pablo (UDP 14550). Final UART map set during wiring.
- MTF-01 on a spare UART (shown as SERIAL1): `SERIAL1_PROTOCOL=1`, `SERIAL1_BAUD=115`, **`SERIAL1_OPTIONS=1024`** (don't forward MAVLink), `FLOW_TYPE=5`, `RNGFND1_TYPE=10`, `RNGFND1_ORIENT=25`. On ArduPilot 4.5+, set the sensor's `mav_id` to 200 in MicoAssistant or it may not be detected.
- **No RTL anywhere indoors.** RTL climbs to `RTL_ALT` (15m default) and flies to a dummy home. Every failsafe and fence action = LAND (fence: `FENCE_ACTION=2` Always Land, or `4` Brake-or-Land).
- No compass indoors: `COMPASS_ENABLE=0` and pick an EKF yaw source that doesn't need it; check the yaw-source docs during bring-up
- Telemetry overlay drawn in the laptop UI (optional: MSP OSD into the WiFiLink)
- Gamepad (on Pablo, `ground/gamepad`, see [GAMEPAD.md](GAMEPAD.md)): **L1+R1 = motor kill**, hold ✕ = takeoff, ○ = land, □ = hold, △ = manual on/off. Manual = **LOITER** (left stick climb/yaw, right stick move; let go = holds position). The link never releases overrides (no receiver → frozen/garbage sticks), it re-sends centred sticks at 4 Hz. If Pablo dies mid-stick the sticks freeze and GCS failsafe lands at 3 s (SITL: ~1.1 m drift at full stick). `FENCE_MARGIN 1` → 1.5 m soft ceiling in manual.

## 6. Safety model (writeup-worthy)
1. **Layered authority:** gamepad kill / pilot > ArduPilot failsafes > arbiter > gesture/voice/LLM
2. **Whitelist-only commands:** the LLM can't produce raw MAVLink; it can only call bounded tools
3. **Bounds:** max step 1.0m, max speed 0.5 m/s indoors, altitude 0.5–2.0m, geofence box
4. **Confirmation** for arm/takeoff; **no in-air disarm** except from the radio
5. **Heartbeat watchdog:** ground stack crash → hold → land
6. **Props-off bench testing** for all new code paths; first flights tethered or in a netted area
7. **Battery handling:** LiPo bag, storage charge, never leave charging unattended

## 6b. People & privacy
- Only enroll people who agreed; reference photos and face embeddings stay local (no cloud), with a delete command
- Demo video: get consent from everyone on camera
- Keep ≥1.5m from people; orbit speed ≤0.5 m/s; ducts stay on

## 7. Roles
| Area | Lead | Support |
|---|---|---|
| CAD, printing, airframe | Matt | Partner (learns CAD basics) |
| Soldering, wiring, ArduPilot setup and tuning | Matt | Partner (practice kit first) |
| SITL environment, CI, test scenarios | Partner | Matt |
| Gesture pipeline | Partner | Matt |
| Follow mode (tracking + controller) | Matt | Partner |
| Voice + LLM/MCP + arbiter | Shared (split by module) | — |
| Integration, flight testing, demo video | Both | — |
| README / writeup / LinkedIn post | Both (each writes about their part) | — |

## 8. Timeline (2-week build sprint)

**Week 0 (order now; while parts ship, ~1–2 wks):** order everything; set up repo + task board; SITL running; link/, arbiter, gesture and voice all working **in SIM**; CAD v1 in Onshape from datasheet dimensions; print test fits. Run the custom.ardupilot.org build check.

| Days | Work | Done when |
|---|---|---|
| **1–2** | Parts arrive: weigh everything, print frame v1, flash ArduPilot, set up wfb-ng on Pablo | Board connects to QGC over USB *and* over the WiFiLink's wfb-ng MAVLink |
| **3–4** | Solder, assemble, props-off motor test, sensor orientation checks (flow!) | Correct motor order/direction; MTF-01 shows flow quality + range |
| **5–6** | First hovers: STABILIZE → ALT_HOLD → LOITER on flow; notch filter; vibration logs | Stable LOITER 60s, drift < ~30cm |
| **7–8** | Ground stack → real drone in GUIDED: takeoff/land, then moves | Gesture + voice commands work on hardware |
| **9–10** | Failsafe tests (Pablo kill, link pull, gamepad kill, low battery), measure metrics | All failsafes land the drone; metrics logged |
| **11–14** | Polish, video shoot, README, LinkedIn post | Published |

*Slack days are built in: hardware first-flight usually takes longer than planned.*

## 8b. Task breakdown

**Workflow:** we build together in person; **GitHub is the shared record**. Every task below becomes a GitHub Issue (label = epic, assignee = owner), tracked on a GitHub Projects board (Backlog → In progress → Review → Done). Code goes through PRs reviewed by the other person. Decisions get a short note in `docs/decisions/`. **Credit is shared**: both listed as authors on the repo, README and posts.

Owner key: **M** = Matt lead · **P** = Partner lead · **B** = both. "Needs" = must finish first.

### E0 – Project setup
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 0.1 | Create repo (structure from §5.1), MIT license, README stub with both authors | M | — | Repo public/private, both have write access |
| 0.2 | GitHub Projects board + labels (one per epic) + issue templates | P | 0.1 | All tasks in this section exist as issues |
| 0.3 | Python env (`uv`/`poetry`), lint/format, pre-commit | P | 0.1 | `make check` passes |
| 0.4 | CI: lint + unit tests on PR | P | 0.3 | Green check on a test PR |
| 0.5 | Both get FAA TRUST certificates | B | — | Certificates saved |
| 0.6 | Place parts order (§9), log order dates and costs | M | Q6 | Orders confirmed |

### E1 – Simulation (start day 1, no hardware needed)
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 1.1 | ArduPilot SITL running on both laptops (Copter) | P | — | SITL quad flies in Mission Planner/QGC |
| 1.2 | Gazebo world: indoor room + camera on the drone + people models | P | 1.1 | Camera feed visible from sim |
| 1.3 | SITL configured like the real drone: no GPS, flow + rangefinder sim, EKF params from §5.3 | M | 1.1 | Sim drone holds LOITER with GPS disabled |
| 1.4 | Scripted test scenarios (takeoff/land, box moves, follow a walking person) | P | 1.2, 2.3 | Scenarios run headless in CI |

### E2 – Link + arbiter (the safety core)
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 2.1 | `link/`: pymavlink wrapper (connect, heartbeat, mode, arm/takeoff/land, position + velocity targets) | M | 1.1 | Same code flies SITL and (later) hardware |
| 2.2 | Auto EKF origin + home on connect | M | 2.1 | GUIDED accepted in SITL without GPS |
| 2.3 | `arbiter/`: command schema, whitelist, step/speed/altitude limits, session box (relative to takeoff point), rate limits, priority (pilot > failsafe > voice > gesture > follow) | B | 2.1 | Unit tests cover every rejection reason |
| 2.4 | Flow-quality gate: block GUIDED/follow when flow quality or rangefinder is bad; tell the pilot to fly manually | M | 2.3 | Low-quality flow in sim → commands rejected with a reason |
| 2.5 | Ground heartbeat + FC GCS failsafe params | M | 2.1 | Kill the laptop script in SITL → drone lands |
| 2.6 | Command log (JSON lines: input, parsed command, accepted/rejected, reason, latency) | P | 2.3 | Log viewer shows a full session |

### E3 – Gesture control
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 3.1 | Webcam capture + MediaPipe Hands landmarks at ≥20 fps | P | — | Live landmark overlay |
| 3.2 | Rule-based classifier for the §3 gesture set + hold-time/debounce | P | 3.1 | ≥90% correct in a 50-trial test per gesture |
| 3.3 | "Command mode" arming gesture (ignores hands until armed) | P | 3.2 | No false commands during 5 min of normal movement |
| 3.4 | Gesture → arbiter → SITL | B | 2.3, 3.2 | Full gesture flight in sim |
| 3.5 | (Stretch) trained classifier on recorded landmark data | P | 3.2 | Beats the rule version on the test set |

### E4 – Voice + LLM/MCP
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 4.1 | Push-to-talk capture + faster-whisper on Pablo/workstation | M | — | Transcript < 500ms after release |
| 4.2 | Tier-1 grammar parser for core commands | P | 2.3 | Core phrases → valid commands |
| 4.3 | Tier-2 local LLM with strict JSON tool schema for free-form phrasing | M | 4.2 | 40 paraphrase test set ≥ 90% correct |
| 4.4 | `mcp_server/`: drone tools (takeoff, move, yaw, land, follow, status) behind the arbiter | M | 2.3 | An MCP client flies SITL; unsafe requests are refused |
| 4.5 | Choose LLM + measure voice → motion latency (target < 1.5s) | M | 4.3 | Latency table in docs |

### E5 – Follow modes
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 5.1 | Person detection (YOLO) + tracking IDs (ByteTrack) on sim camera, then the OpenIPC feed | M | 1.2 | Stable IDs on recorded video |
| 5.2 | Target selection: "follow me" (lock-on gesture), "follow person X" (pointing or voice description → track ID) | B | 5.1, 3.2, 4.3 | Correct target chosen in 9/10 trials |
| 5.3 | Follow controller: yaw to center, distance from box size, rangefinder height → velocity commands at 10–20 Hz | M | 5.1, 2.1 | Follows a walking person in SITL |
| 5.4 | Lost-target behavior (hold, then land after timeout) + re-ID | M | 5.3 | Occlusion test passes in sim |

### E5b – Named-person targeting ("go to Andy")
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 5.5 | Reference gallery: add a person from 1–3 photos → face embedding (InsightFace/ArcFace), stored locally, deletable | P | — | `add_person("Andy", photos)` works; data stays on our machines |
| 5.6 | Search behavior: hover + slow 360° yaw, run face detection + matching on each person track | M | 5.1, 5.5 | Finds the right person among 4+ in recorded video |
| 5.7 | Identity lock: once the face matches, follow that track by body appearance (re-ID) so it survives the face turning away | M | 5.6 | Keeps the right ID through turns/occlusion in 8/10 trials |
| 5.8 | Approach + orbit controller: keep set distance (≥1.5m), yaw to face the person, sideways velocity to circle | M | 5.7, 5.3 | Full orbit in SITL, then on hardware |
| 5.9 | Confidence rules: below match threshold → ask/confirm in UI instead of acting; never approach an unknown match | B | 5.6 | Wrong-person approaches = 0 in tests |
| 5.10 | Face-match accuracy vs distance test (1m / 2m / 3m, lighting) | P | 5.6, hardware | Accuracy table in README |

### E6 – Airframe (CAD + print)
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 6.1 | Collect exact dimensions: Gemfan D76 + duct clearance, WiFiLink 2 board/fan/camera/antennas, FC stack height | M | parts/datasheets | Dimensions sheet in `cad/` |
| 6.2 | Onshape model v1: frame (25.5mm FC mount, 1404 motor pattern), ducts, camera mount, MTF-01 mount, **downward LED mount**, battery strap slots | M | 6.1 | Model reviewed by P |
| 6.3 | Print tests: PETG-CF frame, TPU ducts; check fit + weight | M | 6.2 | All parts fit; frame weight logged |
| 6.4 | Teach-back: P modifies one part in Onshape (e.g., camera angle) | P | 6.2 | P's change merged |

### E7 – Electronics + bring-up (when parts arrive)
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 7.1 | Weigh every part; update weight table | P | parts | Table in repo |
| 7.2 | Flash ArduPilot (MicoAir743v2); load `firmware/params` baseline | M | parts | QGC connects over USB |
| 7.3 | Wiring diagram + UART map (WiFiLink MAVLink on SERIAL2, MTF-01 on SERIAL3, LED) | M | 7.2 | Diagram in `docs/` |
| 7.4 | Solder + assemble (P solders at least one component) | B | 6.3, 7.3 | Assembled, continuity checked |
| 7.5 | Props-off checks: motor order/direction, sensor orientation, flow vs attitude check | B | 7.4 | All checks logged |
| 7.6 | MAVLink over wfb-ng (WiFiLink ↔ FC SERIAL2) → Pablo UDP 14550; gamepad overrides reach the FC | M | 7.2, 7.7 | `link/` connects to the real drone; sticks move in QGC |
| 7.7 | OpenIPC ground station: RTL8812AU patched driver + wfb-ng on Linux laptop/Pablo, pairing key, channel | P | parts | Live 720p/1080p feed in GStreamer |
| 7.8 | WiFiLink 2 config (OpenIPC Configurator / RJ45 web UI: channel, TX power, bidirectional MAVLink telemetry, resolution) + stream into OpenCV ([RADIO.md](RADIO.md)) | P | 7.7 | Live feed in the UI; latency measured |

### E8 – Flight testing + tuning
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 8.1 | First hover STABILIZE/ALT_HOLD (tethered or netted) | M | 7.5 | Stable 30s hover |
| 8.2 | Notch filter + vibration logs (before/after plots) | M | 8.1 | Plots in `docs/` |
| 8.3 | LOITER on flow; drift test | B | 8.2 | < ~30cm drift over 60s |
| 8.4 | **Multi-environment flow test**: 5+ floor types/houses (hardwood, carpet, tile, dim room, glossy floor), with/without the LED | B | 8.3 | Table of flow quality + drift per surface; known-bad surfaces documented |
| 8.5 | Failsafe tests: RC off, laptop killed, low battery, flow lost | B | 8.3, 2.5 | Every case lands safely, on video |

### E9 – Integration on hardware
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 9.1 | GUIDED takeoff/land/moves from `link/` | M | 8.3, 7.6 | Works 10/10 |
| 9.2 | Gesture control on hardware | P | 9.1, 3.4 | Full gesture sequence |
| 9.3 | Voice + LLM on hardware | B | 9.1, 4.4 | Free-form commands work; unsafe ones refused |
| 9.4 | Follow me / follow person X on hardware | M | 9.1, 5.4 | Follows a person across a room |
| 9.5 | Metrics run (§10): latencies, accuracy, drift | P | 9.2–9.4 | Results tables in README |

### E10 – Ship it
| ID | Task | Owner | Needs | Done when |
|---|---|---|---|---|
| 10.1 | Demo video shot list + filming (incl. the refusal shot) | B | 9.x | 60–90s cut |
| 10.2 | README: GIF, architecture, safety model, results, build guide, BOM, STLs | P | 9.5 | Reviewed by M |
| 10.3 | Engineering write-up (decisions, failures, what we'd change) | B | 10.2 | Published |
| 10.4 | LinkedIn co-post (both tagged) + resume bullets | B | 10.1 | Posted |

## 9. Parts list (as ordered, 2026-12-07)

| # | Item | Pick | Price | Notes |
|---|---|---|---|---|
| 1 | FC/ESC AIO | MicoAir743v2-AIO-35A (H743), ArduPilot firmware option | $64.99 (MicoAir store) | 2MB flash, 12 V 2A BEC for the WiFiLink |
| 2 | Motors ×4 | Lumenier ZIP V2 1404 4600KV | ~$66 ($16.59 ea, GetFPV) | 8.3g, includes M2 prop/motor screws |
| 3 | Props | HQProp T76MMX3 V2 tri-blade ×2 packs + Gemfan D76 5-blade ×2 packs | ~$16 | Start on the tri-blade |
| 4 | Flow + ToF | MicoAir MTF-01 | $22.90 (MicoAir store) | 4.5g. Set to mav_apm + mav_id 200 on the bench |
| 5 | Digital camera + VTX + ground adapter | RunCam WiFiLink 2 OpenIPC bundle (incl. RTL8812AU + USB-C hub) | $106.99 (eBay) | Wyvern Link was out of stock everywhere |
| 6 | Ground radio (video + MAVLink) | (included in #5) | $0 | Plugs into Pablo |
| 7 | Manual control | PS4/PS5 controller | $0 (owned) | Replaces the Pocket + RP1 (−~$100) |
| 8 | Bench safety + soldering | smoke stopper, low-ESR cap (35V ~470µF), flux, 63/37 solder, XT30 pigtails, desk fan for the WiFiLink on the bench | ~$35–45 | |
| 9 | Flight batteries | 4× Tattu R-Line 3S 550mAh 95C XT30 | ~$76 ($18.99 ea) | Ships ground |
| 10 | Charger + LiPo bag | ToolkitRC U3 (USB-C, 2–3S) + LiPo bag | ~$10 + bag | Uses an existing ≥30 W USB-C PD charger |
| 11 | Filament | PETG-CF (plates) + TPU 72D (ducts, mounts) | ~$45 | |
| 12 | Hardware | downward LED, Lystaii M2 nylon standoff kit, FC grommets (if not included), 18–28AWG silicone wire, heat shrink, battery strap | ~$20–25 | Nylon only for the stack; motors/props use the steel screws from Lumenier. No USB-UART needed (MTF-01 via serial passthrough) |
| | **Total** | | **~$560–610 + shipping** | Split two ways ≈ $280–305 each |

**Changes from the plan:** Wyvern Link → RunCam WiFiLink 2 (stock), T-Motor → Lumenier motors (lighter, same price), 650 → 550 mAh (−9 g each), M7AC → U3 charger (−~$75), RadioMaster Pocket + RP1 dropped (−~$100).

## 10. Deliverables & metrics
- **Public GitHub repo:** architecture diagram, setup guide, param files, STLs, tests
- **Demo video (60–90s):** voice takeoff → gesture flight sequence → LLM refuses an unsafe command ("fly into the wall") on camera → gesture land
- **Numbers to publish:**
  - Gesture → motion latency (ms, p50/p95)
  - Voice → motion latency (ms), split into speech-to-text, LLM and link time
  - Gesture recognition accuracy (confusion matrix over N trials)
  - Voice command accuracy (N phrases, incl. paraphrases)
  - Hover drift (cm) with/without the notch filter; vibration plots
  - Flight time, takeoff weight
- **Writeup:** a short blog post or README "engineering notes" covering decisions and tradeoffs

## 11. Legal / compliance
- Recreational flying: both of us need the **FAA TRUST** certificate (free, online)
- Under 250g: no registration or Remote ID for recreational use. Weigh the finished build to confirm.
- Indoors is outside FAA airspace rules, but outdoor flights follow recreational rules (line of sight, ≤400ft, airspace checks via B4UFLY)
- Check rules if it ever becomes "commercial" (e.g., paid content) → Part 107

## 12. Risks
| Risk | Mitigation |
|---|---|
| Follow mode loses/swaps target (occlusion, motion blur) | Re-ID features, stop-on-lost-target, low speed, confirm target via UI |
| Printed frame too heavy or vibrates too much | Notch filter, soft-mount, PA-CF; carbon plate in v2 |
| Optical flow drift on plain/dark/glossy floors in other people's homes | Downward LED, flow-quality gate (2.4) that refuses autonomous modes and hands control to the pilot, multi-environment test (8.4); v2 option: onboard visual-inertial odometry |
| Single link: Pablo, wfb-ng or our code fails mid-flight (no independent RC) | GCS failsafe lands in 3s in every mode (SITL-tested); tethered first hovers; kill button on gamepad + keyboard; fallback: add an RP1 + ELRS radio later (~$90, 2g, one UART) |
| WiFiLink MAVLink uplink doesn't work as expected | Bench-test before flight (7.6); fallback: ELRS RP1 in MAVLink mode or ESP32 Wi-Fi bridge |
| Gesture false positives | Hold-time + confidence threshold + "arming" gesture for command mode |
| LLM latency | Grammar tier handles core commands; LLM only for free-form |
| Crashes → broken parts | Print spares; TPU ducts; budget for extra props/motor |

## 13. Future (v2 / Drone #2)
- Follow-me / person tracking from the onboard camera feed
- Onboard companion computer (if weight allows on a larger frame)
- Drone #2: outdoor 5" long-range FPV with goggles (separate budget)
- Custom CAD frame cut in carbon fiber
- Multiple-drone commands ("both drones take off")

---

## 14. Open questions

### Decided
- Budget: ~$560–610 total incl. everything we don't own
- Flight controller: **MicoAir743v2-AIO-35A** (chosen over BETAFPV F405 for flash headroom, Lua, extra UARTs; supports follow modes + future features)
- Owned: multimeter, scale, soldering iron
- CAD: CadQuery script (Onshape for hand edits) · Voice: laptop mic, push-to-talk · Video: **digital, RunCam WiFiLink 2 OpenIPC + RTL8812AU (wfb-ng)** · Frame v1: PETG-CF + TPU
- Motors: T-Motor F1404 4600KV · Batteries: 3S 650mAh XT30 · Props: Gemfan D76 · Charger: ToolkitRC M7AC
- **No RC receiver / no handset (decided 2026-12-04):** MAVLink rides the WiFiLink's wfb-ng link; manual control = PS4/PS5 gamepad on Pablo. SITL-tested with `SIM_RC_FAIL=1`. Saves ~$100
- Ducts + mounts: TPU 72D

### Before ordering
- **Camera lens:** the Wyvern's 14×14 nano camera is gone with the switch to the WiFiLink 2. Its separate micro camera has a 160° lens; measure it when it arrives, and judge whether a narrower lens is needed for face matching after the first test flights.

### During the build
- **Q9 – LLM:** which local model on Pablo/workstation, target < 1.5s voice → motion
- **Flying space (decided):** any indoor space, not tied to a mat. Handled by the downward LED, flow-quality gate and a session box set relative to the takeoff point. Test in 5+ homes (task 8.4).
- **Process (decided):** build in person; GitHub Issues/Projects/PRs as the shared record
- **Credit (decided):** shared equally, both authors, MIT license, co-post on LinkedIn
