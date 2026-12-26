# Build & Implementation Guide — Gesture/Voice Indoor Drone

> **Companion to `PROJECT.md`** (which covers *what* and *why*). This file covers *how*, step by step.
> **Version:** 1.1 (no RC receiver) · **Last updated:** 2026-12-04 · **Owners:** Matt (M) + Partner (P)
>
> **Legend:** ✅ = done-when check · ⚠️ = verify against current official docs before relying on it (parameter names and defaults change between versions) · 🔒 = safety-critical step, never skip

---

## Contents
0. How to use this guide
1. Tools, accounts & software
2. Phase A — Repo & dev environment
3. Phase B — Simulation (SITL) with no GPS
4. Phase C — Ground software, module by module
5. Phase D — Parts arrival: inventory & bench prep
5b. Phase D2 — Frame assembly (dry fit, v0.7.1 frame)
6. Phase E — Wiring & soldering
7. Phase F — Firmware: ArduPilot, MTF-01, OpenIPC (video + MAVLink)
8. Phase G — ArduPilot parameter baseline
9. Phase H — Props-off bring-up
10. Phase I — First flights & tuning
11. Phase J — Hardware integration of the ground stack
12. Phase K — Test protocols & metrics
13. Safety SOPs & checklists
14. Troubleshooting
15. 3D printing — parametric frame (v0.7.1)

---

## 0. How to use this guide

- Work **top to bottom**. Phases B–C (software in sim) run **while parts ship**; D onward needs hardware.
- Each step maps to a task ID in `PROJECT.md §8b` (shown as `[T x.y]`). Close the GitHub issue when the ✅ check passes.
- Anything with a number you weren't sure of goes in `docs/decisions/` with what you measured.
- Rule of thumb: **sim first, props off second, tethered third, free flight last.**

---

## 1. Tools, accounts & software

### 1.1 Hardware tools (owned ✔ / to buy)
| Tool | Status | Notes |
|---|---|---|
| Soldering iron | ✔ | Fine conical or small chisel tip; 350–380°C for signal pads, hotter for battery pads |
| Multimeter | ✔ | Continuity + voltage; check for shorts before every first power-up |
| Gram scale | ✔ | 0.1g resolution ideal |
| Solder (63/37 leaded, 0.6–0.8mm) + flux pen | buy | Flux makes tiny pads easy |
| Helping hands / PCB holder | buy (optional) | |
| Smoke stopper (fused XT30 tester) | **buy, ~$10** 🔒 | Saves the FC if there's a short on first power-up |
| Hex drivers 1.5/2.0mm, small pliers, flush cutters, tweezers | buy if missing | |
| Kapton tape, heat shrink, zip ties | buy | |
| USB-UART adapter (CP2102/FTDI, 3.3V) | in BOM | For MTF-01 config |

### 1.2 Accounts
- GitHub (shared repo + Projects board)
- Onshape (free plan = public documents; fine for an open-source project)
- FAA TRUST certificate (both) `[T 0.5]`

### 1.3 Software (install on both laptops; Linux required for the video ground station)
| Software | Purpose | Notes |
|---|---|---|
| Ubuntu 22.04/24.04 (native or dual-boot) | Ground station, SITL, wfb-ng | WSL is fine for SITL but **not** for the USB Wi-Fi video adapter |
| Python 3.11+, `uv` (or poetry) | Ground stack | |
| ArduPilot source (`ardupilot` repo) | SITL | |
| Gazebo Harmonic + `ardupilot_gazebo` plugin | Camera/people sim | ⚠️ check the plugin README for the supported Gazebo version |
| Mission Planner (Windows) or **QGroundControl** (Linux) | Config, calibration, logs | QGC on Linux is simplest |
| MAVProxy | CLI ground station, log tools | `pip install MAVProxy` |
| MicoAssistant (MicoAir) | MTF-01 config | Windows tool, via USB-UART |
| wfb-ng + patched RTL8812AU driver | Digital video ground side | See §7.4 |
| GStreamer + OpenCV built with GStreamer | Video into Python | `opencv-python` wheels often lack GStreamer; see §4.2 |
| Ollama (or llama.cpp) on Pablo/workstation | Local LLM | |
| ESC configurator (web) for Bluejay | Check ESC settings | esc-configurator.com |

---

## 2. Phase A — Repo & dev environment `[T 0.1–0.4]`

### 2.1 Create the repo
```bash
mkdir drone && cd drone && git init
mkdir -p docs/decisions cad firmware sim ground/{link,arbiter,gesture,voice,follow,mcp_server,ui,video} tests media
```
- `LICENSE` = MIT, both names in `README.md` "Authors".
- `.gitignore`: `__pycache__/`, `.venv/`, `*.bin` logs, `media/raw/`, **`ground/follow/gallery/`** (face data never goes to GitHub 🔒).

### 2.2 Python project
```bash
uv init --package
uv add pymavlink numpy opencv-python mediapipe pydantic rich
uv add --dev pytest ruff pre-commit
```
- `ruff` for lint+format, `pytest` for tests, `pre-commit` runs both.
- ✅ `uv run pytest` passes on an empty test; CI (GitHub Actions) runs `ruff check` + `pytest` on every PR.

### 2.3 Branch & PR rules
- `main` is protected; work on `feat/<task-id>-short-name`.
- Every PR: linked issue, what changed, how tested. Reviewer = the other person.
- Hardware changes (wiring, params) go in PRs too: `firmware/params/*.param`, `docs/wiring.md`.

---

## 3. Phase B — Simulation (SITL) with no GPS `[T 1.1–1.4]`

### 3.1 Build and run SITL
```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y && . ~/.profile
cd ArduCopter && sim_vehicle.py -v ArduCopter --console --map -w
```
✅ Quad arms and takes off in GUIDED from the MAVProxy console (`mode guided`, `arm throttle`, `takeoff 1`).

### 3.2 Make SITL behave like our drone (no GPS, flow + rangefinder) `[T 1.3]`
Use the repo's `sim/sitl_indoor.parm` (names verified against Copter-4.7.3) and start SITL with:
```bash
ARDUPILOT=~/ardupilot sim/run_sitl.sh        # MAVLink on tcp:127.0.0.1:5760
```
Note from ArduPilot's own optical-flow autotests: the EKF needs flow healthy before position modes work; if GUIDED takeoff is refused on the ground, take off in ALT_HOLD and switch to GUIDED/LOITER in the air.
- Set the EKF origin from the ground stack (see §4.3) — same code path as the real drone.
✅ With GPS off, the sim drone holds LOITER and accepts GUIDED moves after the origin is set.

### 3.3 Gazebo world with a camera and people `[T 1.2]`
- Use `ardupilot_gazebo` (iris model) → add a forward-facing camera sensor, pitched ~10° up, 1280×720.
- World: a 6×6m room with textured floor, 3–5 standing/walking person models (static meshes first, then scripted paths).
- Stream the Gazebo camera out (gz-transport → GStreamer UDP or the plugin's streaming) to `udp://127.0.0.1:5600` so **the same video ingest code** reads sim and real video.
✅ `ground/video` shows the sim camera feed at ≥15 fps.

### 3.4 Scripted scenarios `[T 1.4]`
`sim/scenarios/*.py` (pytest-driven, headless):
1. `test_takeoff_land` — arm → takeoff 1.0m → land; assert landed, disarmed.
2. `test_box_moves` — 4 moves of 0.5m; assert final position within 0.2m of target.
3. `test_reject_out_of_box` — command 5m move; assert arbiter rejected, drone didn't move.
4. `test_gcs_loss_lands` — kill ground heartbeat; assert mode becomes LAND within timeout.
5. `test_follow_walker` — person walks a path; assert distance stays 1.5–2.5m.
✅ Scenarios 1–4 run in CI (SITL without Gazebo); 5 runs locally.

---

## 4. Phase C — Ground software, module by module

### 4.0 Data flow & message contract
All modules talk to the **arbiter** using one schema (pydantic):
```python
class Command(BaseModel):
    source: Literal["pilot_ui","voice","gesture","follow","mcp"]
    action: Literal["arm_takeoff","land","hold","move","yaw","velocity","follow","goto_person","stop_follow","abort"]
    dx: float = 0; dy: float = 0; dz: float = 0      # meters, body frame (fwd, right, down)
    yaw_deg: float = 0
    vx: float = 0; vy: float = 0; vz: float = 0; yaw_rate: float = 0   # for follow
    target: str | None = None                         # person name / track id
    confidence: float = 1.0
    t_input: float                                    # timestamp when the human acted (for latency)
```
Arbiter returns `Decision(accepted: bool, reason: str, sent: dict | None)`, and **every decision is logged** (JSONL) `[T 2.6]`.

### 4.1 `ground/link` — MAVLink wrapper `[T 2.1, 2.2, 2.5]`
Responsibilities: connect, heartbeat, mode changes, arm/takeoff/land, position + velocity targets, telemetry cache.
```python
from pymavlink import mavutil
m = mavutil.mavlink_connection("udpin:0.0.0.0:14550")   # real drone: wfb-ng MAVLink on Pablo (SITL: tcp:127.0.0.1:5760)
m.wait_heartbeat()

def set_origin(m):   # required with no GPS  [T 2.2]
    m.mav.set_gps_global_origin_send(m.target_system, 0, 0, 0)  # dummy lat/lon/alt (1e7 deg, mm)
    # then set home to current position via MAV_CMD_DO_SET_HOME (param1=1)

def move_body(m, dx, dy, dz):   # relative move in body frame
    MASK_POS_ONLY = 0b0000_1111_1111_1000
    m.mav.set_position_target_local_ned_send(0, m.target_system, m.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, MASK_POS_ONLY, dx, dy, dz, 0,0,0, 0,0,0, 0,0)

def velocity_body(m, vx, vy, vz, yaw_rate):   # follow mode, send at 10–20 Hz
    MASK_VEL_YAWRATE = 0b0000_0101_1100_0111
    m.mav.set_position_target_local_ned_send(0, m.target_system, m.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, MASK_VEL_YAWRATE, 0,0,0, vx,vy,vz, 0,0,0, 0, yaw_rate)
```
- ⚠️ Confirm type-mask bits and `BODY_OFFSET_NED` vs `BODY_NED` behavior against the ArduPilot "Copter commands in Guided mode" page.
- Ground heartbeat: send `HEARTBEAT` at 2 Hz from the ground stack; ArduPilot's GCS failsafe handles loss (§8).
- Telemetry cache (thread): attitude, local position, rangefinder, `OPTICAL_FLOW` quality, battery, mode, armed.
✅ Same module flies SITL now and the real drone later — only the connection string changes.

### 4.2 `ground/video` — one ingest for sim and real `[T 7.7–7.8]`
```python
PIPE = ("udpsrc port=5600 caps=application/x-rtp,media=video,encoding-name=H265 ! "
        "rtph265depay ! h265parse ! avdec_h265 ! videoconvert ! appsink drop=1 max-buffers=1")
cap = cv2.VideoCapture(PIPE, cv2.CAP_GSTREAMER)
```
- ⚠️ OpenIPC may stream H.264 or H.265 depending on config; match the depay/decoder. Use `nvh265dec`/VA-API if available for lower CPU.
- `pip` OpenCV usually lacks GStreamer: either `apt install python3-opencv` (system OpenCV with GStreamer) or read frames via GStreamer's Python bindings (`gi`) into numpy.
- Always grab the **newest** frame (`drop=1 max-buffers=1`); stale frames = laggy follow.
✅ Frame timestamps logged; measured glass-to-app latency recorded (§12).

### 4.3 `ground/arbiter` — safety core `[T 2.3, 2.4]`
Checks, in order (first failure rejects):
1. **Link healthy** (heartbeat < 1s old) and **mode** allows it (GUIDED for autonomous; anything else = reject + tell pilot).
2. **Whitelist** action for this source (e.g., `follow` source can only send `velocity`).
3. **Priority / lock**: abort > pilot_ui > voice > gesture > follow; a higher source pre-empts for 2s.
4. **Flow-quality gate**: flow quality above threshold and rangefinder healthy for the last 1s, else reject with "fly manually".
5. **Bounds**: step ≤ 1.0m, speed ≤ 0.5 m/s, yaw rate ≤ 60°/s, altitude 0.4–2.0m.
6. **Session box**: predicted position stays inside the box around takeoff point (default ±2.0m XY).
7. **Rate limit**: discrete commands ≥ 0.5s apart; velocity stream ≤ 20 Hz.
8. **Confidence**: below threshold (gesture 0.8, voice-LLM 0.7, face match per §4.7) → reject or ask the UI to confirm.
- Arm/takeoff requires a confirm step (second gesture hold or UI click).
- Unit test **every** rejection reason. ✅ 100% branch coverage on `arbiter/`.

### 4.4 `ground/gesture` `[T 3.1–3.5]`
- MediaPipe Hands on the laptop webcam (not the drone camera), 640×480, ≥20 fps.
- Features: finger extended/curled flags, palm normal, wrist velocity (swipes).
- **Command mode**: both palms open for 1.5s = "listening" (UI shows it); auto-exit after 10s idle.
- Each gesture needs a **hold time** (0.6–1.0s) + debounce; swipes need a minimum wrist travel.
- Output `Command(source="gesture", confidence=...)`.
- Collect a small labeled landmark dataset while testing (`data/gestures/*.jsonl`) for the stretch classifier `[T 3.5]`.
✅ 50 trials per gesture ≥ 90%; 5 min of normal movement = 0 false commands.

### 4.5 `ground/voice` `[T 4.1–4.5]`
1. Push-to-talk (hold spacebar) → record 16 kHz mono.
2. `faster-whisper` (small/medium model, GPU on Pablo or workstation) → text.
3. **Tier 1 grammar** (regex) for core phrases: take off / land / stop / up|down|left|right|forward|back [number] [meters|a little] / turn [left|right|around] / follow me / go to <name> / abort.
4. **Tier 2 LLM** only if Tier 1 fails: local model via Ollama with **JSON-schema-constrained output** matching `Command`. System prompt lists allowed actions and limits; anything else → `{"action":"hold"}` + explanation to the UI.
5. Log each stage's time: record end → transcript → parsed → arbiter → MAVLink sent.
- ⚠️ "abort" must be handled by Tier 1 instantly, never wait for the LLM.
✅ 40-phrase paraphrase set ≥ 90%; core commands < 1.0s, LLM path < 1.5s.

### 4.6 `ground/mcp_server` `[T 4.4]`
- Python MCP SDK (FastMCP). Tools: `takeoff(height_m)`, `land()`, `move(dx,dy,dz)`, `yaw(deg)`, `follow(target)`, `goto_person(name)`, `status()`.
- Every tool builds a `Command(source="mcp")` and goes through the arbiter; tool result returns the arbiter's reason on rejection (this is the "LLM refuses unsafe command" demo shot).
✅ An MCP client (e.g., Claude Desktop or a local agent) flies SITL; "fly into the wall" gets refused with a reason.

### 4.7 `ground/follow` — follow & "go to Andy" `[T 5.1–5.10]`
**Pipeline per frame:** person detection (Ultralytics YOLO, `person` class) → tracker (ByteTrack) → for the locked track: face detect + embed (InsightFace/ArcFace) and body appearance features (re-ID).
- **Gallery** `[T 5.5]`: `add_person(name, photos)` → average of normalized face embeddings, saved locally in `ground/follow/gallery/` (gitignored) with `delete_person(name)`.
- **Search** `[T 5.6]`: hover, yaw at 20°/s; for each track with a visible face compute cosine similarity to the target; accept when similarity ≥ threshold on **3 consecutive frames** (tune threshold from §12 data).
- **Lock** `[T 5.7]`: store the track ID + body features; if the track is lost, re-acquire by body similarity, confirm by face when visible.
- **Controller** `[T 5.3, 5.8]` (all outputs clamped by the arbiter):
  - Yaw rate = Kp_yaw × horizontal pixel error (keep target centered)
  - Forward vx = Kp_dist × (target_box_height − current_box_height) → keeps distance ~1.5–2.0m
  - Orbit: add constant sideways vy (0.2–0.4 m/s) while yaw keeps the person centered
  - Altitude: hold via rangefinder (no vz unless commanded)
- **Lost target** `[T 5.4]`: zero velocity → hold → if not found in 5s, land or return control to the pilot.
- **Confidence rule** `[T 5.9]`: never approach a person with similarity below threshold; UI shows "Is this Andy?" instead.
✅ See §12 for accuracy/range tests.

### 4.8 `ground/ui`
- Simple local web UI (FastAPI + a canvas) or an OpenCV window to start: video with boxes/names, telemetry (mode, battery, height, flow quality), command log with accept/reject reasons, "confirm target" buttons, big **ABORT** button.

---

## 5. Phase D — Parts arrival: inventory & bench prep `[T 7.1]`

1. Check every item against `PROJECT.md §9`; photograph everything for the build log.
2. **Weigh each part** → `docs/weights.md` (frame parts come later from printing).
3. Inspect FC for solder bridges/damage under good light.
4. Charge LiPos to **storage voltage** first (≈3.8V/cell) to check the charger and the packs.
5. Pair the PS4/PS5 controller with Pablo (USB or Bluetooth) and check it shows up: `ls /dev/input/js*`.
✅ Weight table filled; all packs balance-charge without errors.

---

## 5b. Phase D2 — Frame assembly (dry fit, v0.7.1 frame) 🔒 no battery, no props

Do this **before soldering** so every wire is cut to a length you've seen. Front = the camera end. The plate's flat face is the top; the ribs (landing skids) face down.

**Parts:** main plate (PETG-CF), 2 × `duct` (rear) + 2 × `duct_front` (notched lip, front), top deck (PETG-CF), battery pad (TPU), camera mount 10° (TPU), 4 motors, FC, WiFiLink 2 + camera, MTF-01, metal M2 nuts + screws, Lystaii nylon standoff kit, FC grommets, battery strap.

1. **Nuts into the plate.** Press a metal M2 nut (4.0 mm across flats) into each hex pocket on the rib side: 12 at the duct-tab holes, 4 around the centre window for the MTF-01. Snug is fine; a dab of CA holds a loose one.
2. **Motors.** Each sits on its round pad on the flat face, wires pointing toward the centre along the arm. Screws come up from the rib side into the motor, through the slots (they fit anywhere along the slot). Use the motor's own short screws. Thread one into a bare motor first: it must stop before the copper windings. The motor should spin freely after tightening.
3. **Ducts.** Notched ducts on the two **front** motors, notches facing the camera (either side of the tab that points at the centre); plain ducts at the rear. Line up the 3 tabs over the 3 holes, keep each motor's wires in the duct's wire notch, then M2 × 6 (or × 8) down through each tab into its nut. Stop when the head seats: the duct is TPU. Spin each prop by hand later: no rubbing.
4. **MTF-01 (flow sensor).** Brass tubes = lenses (point at the floor); white plug = top.
   1. Plug its cable in now (the FC will sit right above it later).
   2. Push an M2 × 8 screw down through each corner hole from the plug side. On the lens side, spin a **nylon nut** up each screw until it touches the board. These 4 nuts are spacers: they hold the board 1.6 mm off the plate so its small parts don't touch it.
   3. Lower it onto the plate: lenses into the window in the middle, the 4 screws into the 4 holes around the window (long side of the board front-to-back).
   4. Tighten each screw into the metal nut in the pocket underneath until snug.
   5. Write down which way the plug points (front/back/left/right) for `FLOW_ORIENT_YAW`.
![Centre stack, side view](img/stack_side_view.png)

5. **Stack (the 4 holes 25.5 mm apart around the middle).** Male-female (M-F) standoff = threaded post on one end, threaded hole on the other.
   1. **Level 1:** a **10 mm** M-F standoff on each hole, post up; M2 × 6 screw up from under the plate into it.
   2. **FC:** rubber grommets in its 4 holes, then lower it onto the posts. Pick the rotation that keeps the USB-C port reachable and the motor pads near their motors; note which way its arrow points (for `AHRS_ORIENTATION`). Plug the MTF-01 cable into the FC's GPS port.
   3. **Check:** look from the side: the FC's lowest parts must clear the MTF-01's white plug (~1 mm). If they touch, add a nylon nut on each post under the FC.
   4. **Level 2:** a **6 mm** M-F standoff onto each post sticking through the FC. Snug, but don't squash the grommets.
   5. **WiFiLink 2:** plug its 6-pin cable into the FC's HD VTX (DJI) port, then lower it onto the posts.
   6. **Level 3:** a **10 mm** then a **6 mm** M-F standoff on each post (16 mm total).
   7. **Deck** on the posts, nylon nut on each.
   8. **Check:** ~3 mm of air between the top of the WiFiLink fan and the deck. Touching → add a nylon nut per post under the deck.
6. **Camera.** Camera mount on the nose holes (2 × M2 × 6). Camera in the mount by its two side screws (brass holes), lens forward. Check it clears the front ducts at your chosen tilt.
7. **Battery.** Pad on the deck, ridges up, slots over the deck's strap slots, stop at the rear. Battery on top, leads out the back, rear end against the stop, strap through pad + deck.
8. **Checks before soldering:**
   - Nothing rubs: props (when fitted) spin freely in every duct; nothing pokes into a duct.
   - **Balance:** lift on two fingertips under the middle of the four motors with the battery on. Nose drops → `battery_pad_stop_fwd2`; tail drops → `battery_pad_stop_back2`.
   - Route each motor's wires to its FC pad and **mark the cut length**; plan the XT30 lead out the rear.
   - Weigh the assembled frame and log it in `docs/weights.md`.

✅ Everything fits dry, props spin free, wire lengths marked.

---

## 6. Phase E — Wiring & soldering `[T 7.3–7.4]`

### 6.1 Before you solder
- Get the **MicoAir743v2-AIO pinout** (manufacturer page / ArduPilot board page) and fill this table in `docs/wiring.md`. ⚠️ The UART numbers below are placeholders until checked against the pinout.

| Device | Power | Signal | FC pads (fill in) | ArduPilot port |
|---|---|---|---|---|
| MTF-01 flow/ToF | 5 V from the GPS port, GND | TX→FC RX, RX→FC TX | UART3 (GPS port) | SERIAL3 (MAVLink1, 115) |
| RunCam WiFiLink 2 | **12 V from the FC's HD VTX connector** (needs 9–22 V; never straight 5 V) | **6-pin cable to the HD VTX port = our only command link** (FC TX→VTX RX, FC RX→VTX TX) | UART2 | SERIAL2 (MAVLink2, 115) |
| Downward LED | v1: FC 5V pad (always on). Later: GPIO → tiny MOSFET module | — | pad __ | (later) RELAYx / GPIO |
| Battery | XT30 pigtail to main pads | — | BAT+/BAT− | — |
| Motors ×4 | ESC motor pads | — | M1–M4 | — |

### 6.2 Order of work
1. **Battery lead** (XT30 pigtail, ~18–20AWG) to main pads. Add the capacitor if the FC kit includes one. 🔒 Check polarity twice.
2. **Continuity test**: BAT+ to BAT− must NOT beep.
3. **Motors**: trim wires to length (leave slack for duct clearance), tin, solder. Motor wire order doesn't matter yet (direction set in software/ESC).
4. **MTF-01** on its UART; mount facing straight down, clear view of the floor, away from the battery shadow.
5. **WiFiLink 2**: the 6-pin cable to the FC's HD VTX connector (check pin 1 = 12 V against the FC diagram BEFORE power), antennas (2 dipoles, vertical-ish, away from each other), camera cable routed without sharp bends.
6. **LED** last.
7. Heat shrink / Kapton where anything could touch carbon or screws.
8. 🔒 **First power-up through the smoke stopper.** If it trips → unplug, find the short.

### 6.3 Soldering tips for tiny pads
- Flux, tin the pad, tin the wire, then join in 1–2 seconds.
- Use 26–28AWG for signal, 22AWG for VTX power, 18–20AWG for battery.
- Your partner solders at least the MTF-01 or LED (counts for `[T 7.4]`).
- **No perfboard needed:** every device wires straight to FC pads or plugs into its connector.

---

## 7. Phase F — Firmware

### 7.1 ArduPilot on the MicoAir743v2 `[T 7.2]`
1. Download the board's firmware from `firmware.ardupilot.org` (Copter, latest stable, folder named for this board ⚠️ confirm exact target: MicoAir743v2 vs MicoAir743-AIO).
2. **First flash**: DFU mode (hold BOOT, plug USB) → flash `*_with_bl.hex` (STM32CubeProgrammer or `dfu-util`).
3. Later updates: `.apj` via QGC/Mission Planner.
4. Save the firmware version in `firmware/README.md`.
✅ QGC connects over USB, shows attitude moving when you tilt the board.

### 7.2 Command link: MAVLink over the WiFiLink (no RC receiver)
The drone has no RC receiver. MAVLink rides the same wfb-ng link as the video: FC SERIAL2 (HD VTX port) ↔ WiFiLink telemetry UART ↔ 5.8GHz ↔ RTL8812AU on Pablo → UDP 14550.
1. FC: set by `firmware/params/wavelock_real.parm` (`SERIAL2_PROTOCOL 2`, `SERIAL2_BAUD 115`).
2. WiFiLink (OpenIPC Configurator or web UI; see [RADIO.md](RADIO.md)): telemetry **on**, serial port = the one wired to the FC, same baud, MAVLink mode, **bidirectional** (uplink enabled).
3. Pablo: wfb-ng ground station running with the telemetry stream enabled → MAVLink on UDP 14550.
4. Gamepad: plugged into Pablo; ground code sends RC overrides for **all four** sticks at ≥10 Hz.
✅ QGC on Pablo (or `ground/link` with `udpin:0.0.0.0:14550`) connects **over the air**; moving the gamepad sticks moves RC1–RC4 in QGC. 🔒 Don't fly until this passes.

### 7.3 MTF-01
1. Connect to MicoAssistant: USB-UART adapter, **or no adapter** using ArduPilot serial passthrough (FC on USB, `SERIAL_PASS1 0`, `SERIAL_PASS2 3` for the MTF-01 on SERIAL3, then MicoAssistant on the FC's COM port; see MicoAir's "Serial Passthrough" guide).
2. Set output protocol **mav-apm**; set **mav_id = 200** (needed on ArduPilot 4.5+). The parameter file already sets SERIAL3 for it.
3. Save; reconnect to the FC.
✅ QGC/MAVProxy shows `OPTICAL_FLOW` and rangefinder distance changing as you move it over a textured surface.

### 7.4 OpenIPC: WiFiLink 2 + ground station `[T 7.7–7.8]`
Everything is in **[RADIO.md](RADIO.md)**:
- **Pablo:** run `bash ground/radio/setup_pablo_radio.sh`. It installs the patched RTL8812AU driver (compile-tested on Pablo's kernel 7.0) and blocks the kernel's own `rtw88_8812au`, then sets up wfb-ng, the channel and the key.
- **WiFiLink 2:** copy `gs.key` from its microSD card. Set the same channel (161) and the lowest TX power, and turn on bidirectional MAVLink telemetry at 115200 on the FC cable's UART.

✅ `wfb-cli gs` shows decrypted packets, `python -m ground.video.view --codec h265` shows the camera, and the gamepad moves RC1–4 in QGC over the air.

---

## 8. Phase G — ArduPilot parameter baseline

**The file is ready: [`firmware/params/wavelock_real.parm`](../firmware/params/wavelock_real.parm).** Load it in QGC (Parameters → Load from file → Write) and reboot **twice**: flow, rangefinder and notch sub-parameters only appear after the first reboot. Commit every later change with a reason.

What's in it:
- Ports for the MicoAir743v2 target: WiFiLink on SERIAL2 (HD VTX connector, MAVLink2), MTF-01 on SERIAL3 (GPS port, MAVLink1, no forwarding).
- No GPS, no compass (yaw source None), flow + rangefinder EKF.
- Battery failsafe at 3.5 V/cell (keeps the WiFiLink above its 9 V minimum).
- DShot600 with bi-directional RPM feeding the harmonic notch.
- No-receiver handling and every failsafe, fence and speed limit.

How it's checked:
- **Names and ranges** against the ArduPilot 4.7.3 metadata: `python3 firmware/params/check_params.py --pdef ~/ardupilot/apm.pdef.json firmware/params/wavelock_real.parm`. This matters because ArduPilot **silently ignores** unknown names. That's how `WPNAV_SPD` (not a 4.7 name; it's `WP_SPD`) went unnoticed and the sim flew GUIDED moves at the 10 m/s default.
- **Same behaviour as the sim:** `tests/test_params.py` fails if a behaviour parameter (failsafes, fence, limits, EKF sources) differs from `sim/sitl_indoor.parm`. All 14 SITL flights run with those exact rules.
- **Bench-only values** (frame offsets, rangefinder ground clearance, battery voltage calibration, pole count) are marked `BENCH` in the file.

---

## 9. Phase H — Props-off bring-up `[T 7.5–7.6]` 🔒 **props OFF for this whole phase**

1. **Board orientation** (`AHRS_ORIENTATION`) — tilt nose down → horizon shows nose down.
2. **Accelerometer calibration** (6-position) and **level** calibration.
3. **Gamepad** (`python -m ground.gamepad.live --show` first): in manual (△) the sticks move RC1–RC4 in QGC the right way (right stick up → RC2 *below* 1500 = forward; left stick up → RC3 above 1500); centred = 1500. **L1+R1 → motors stop** (props off!). 🔒
4. **Motor test** (QGC Motor Test, 5–10% throttle, one at a time): order A-B-C-D matches ArduPilot's Quad-X diagram; directions correct. Fix direction in ESC configurator or with `SERVO_BLH_RVMASK`.
5. 🔒 **Flow vs attitude check**: with the drone in hand over a textured floor, roll and pitch it; in the log/graph, `OF.flowX/flowY` must track `OF.bodyX/bodyY`. If they're inverted or swapped → fix `FLOW_ORIENT_YAW`. **Do not fly LOITER until this passes** (a wrong sign = flyaway).
6. **Rangefinder**: raise/lower by hand → distance tracks real height (check 0.1m–2m).
7. **Failsafe drills (props off)**: unplug the RTL8812AU from Pablo → LAND within 3s in GUIDED *and* in LOITER (manual); kill the ground script → LAND; unplug the controller in manual → hold; L1+R1 → motors stop.
8. **Over-the-air link**: `ground/link` connects via wfb-ng MAVLink (UDP 14550) and reads telemetry.
✅ All 8 checks logged in `docs/bringup.md` with screenshots.

---

## 10. Phase I — First flights & tuning `[T 8.1–8.5]`

### 10.1 First hover (tethered or in a netted space)
- Tether: light line from the frame center to a weight, ~1m slack, so it can't leave a small area.
- **STABILIZE** first: arm, raise throttle smoothly until light on the skids, then a 1–2s hop. Land. Check motor temps by touch (warm OK, hot = problem).
- Then **ALT_HOLD** hover 30s. Enable `MOT_HOVER_LEARN`.

### 10.2 Vibration & notch filter
1. Fly 60s hover with IMU batch logging on.
2. Analyze FFT (Mission Planner FFT tool or `ardupilot` filter review web tool).
3. Set `INS_HNTCH_*` (RPM-based mode 3 with bi-dir DShot), refly, compare.
4. Save **before/after plots** to `docs/` (write-up material).
✅ VIBE values in the "good" range per ArduPilot docs; clean FFT.

### 10.3 LOITER on flow
- Good lighting (LED on), textured floor. Take off in ALT_HOLD → switch to LOITER at ~1m.
- Hands off sticks 60s; measure drift (tape marks on floor or overhead video).
- If it "toilet-bowls" or slides: recheck flow orientation, flow quality, rangefinder, vibration.
✅ Drift < ~30cm over 60s.

### 10.4 Basic tune
- Run **AutoTune** only once stable and with space (it moves around a lot) — or keep default PIDs if it flies well; small ducted whoops are often fine with modest tuning. Record whatever you change.

### 10.5 Multi-environment flow test `[T 8.4]`
For each location (5+ homes/floors: hardwood, carpet, tile, dim room, glossy floor), LED off and on:
| Location | Floor | Lux (phone app) | Flow quality avg | Drift 60s | LED needed? | Notes |
✅ Table published in README; known-bad surfaces documented.

### 10.6 Failsafe flight tests `[T 8.5]` (at 0.5–1m height, clear space)
- RC off → lands. Laptop script killed in GUIDED → lands. Low-battery threshold → lands. Cover flow sensor → arbiter blocks autonomy and EKF failsafe behaves as configured.
✅ Every case on video.

---

## 11. Phase J — Integration of the ground stack `[T 9.1–9.5]`

Order (each step 10/10 successes before the next):
1. `ground/link` GUIDED: takeoff 1.0m → hold 10s → land.
2. Single moves: 0.5m forward/back/left/right; yaw 90°.
3. **Gesture** control of 1–2 (pilot's thumb on SC kill switch at all times 🔒).
4. **Voice** Tier 1, then Tier 2 LLM.
5. **MCP** tools, including the refusal demo.
6. **Follow me** at 0.3 m/s with one person in the room.
7. **Go to Andy** with 2 people, then 4+.
Two-person rule: one person operates the ground stack, the other holds the radio as safety pilot.

---

## 12. Phase K — Test protocols & metrics `[T 9.5, 5.10]`

| Metric | How to measure | Target |
|---|---|---|
| Glass-to-app video latency | Film a phone stopwatch with the drone camera; screenshot laptop showing both phone + video | < 150 ms |
| Gesture → motion latency | Log `t_input` (gesture recognized) → MAVLink sent → first attitude change in telemetry | p50 < 400 ms |
| Voice → motion latency | PTT release → transcript → parse → sent → motion; per-stage table | core < 1.0 s, LLM < 1.5 s |
| Gesture accuracy | 50 trials × each gesture, 3 people, 2 lighting conditions → confusion matrix | ≥ 90% |
| Voice accuracy | 40 phrases × 2 speakers (incl. paraphrases) | ≥ 90% |
| Face-match accuracy vs distance | 1 / 2 / 3 m, frontal + 30° angle, 2 lighting levels, 4+ enrolled people | report curve; pick threshold |
| Wrong-person approaches | Count during all go-to tests | 0 |
| Hover drift | 60s LOITER, per surface (§10.5) | < 30 cm on normal floors |
| Flight time | Hover until low-battery land, 3 packs avg | record |
| Takeoff weight | Scale, ready to fly | < 250 g |

All raw results → `docs/results/*.csv`; plots generated by a script in `tests/analysis/`.

---

## 13. Safety SOPs & checklists 🔒

### Preflight (every flight)
- [ ] Props secure, no cracks; ducts intact
- [ ] Battery charged, no puffing, strap tight
- [ ] Radio on **first**, then drone
- [ ] Kill switch (SC) tested: arm → flip SC → motors stop
- [ ] Mode switch in ALT_HOLD for takeoff
- [ ] Flow quality + rangefinder OK on the UI
- [ ] Room clear; people ≥ 1.5m away and know a flight is starting; pets out
- [ ] Safety pilot named (holds the radio, thumb near kill)

### Post-flight
- Disarm → unplug battery → radio off last. Note flight in `docs/flightlog.md` (date, pack, duration, issues).

### LiPo handling
- Charge in the LiPo bag on a non-flammable surface, never unattended.
- Storage-charge packs not used within 2 days. Retire puffed or damaged packs (discharge + recycle).

### People & privacy
- Enroll only people who agree; delete their gallery entry on request.
- Consent from everyone in published video.

---

## 14. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Won't arm: "Need Position Estimate" | No EKF origin / flow not healthy | Send origin; check flow quality, rangefinder |
| LOITER drifts in one direction / circles | Flow orientation wrong, vibration, poor floor texture | Redo flow-vs-attitude check; notch; LED; textured mat |
| Flyaway tendency in LOITER | 🔒 Flow sign inverted | Land immediately (ALT_HOLD/kill), fix `FLOW_ORIENT_YAW` |
| Height jumps over furniture | Rangefinder as height source | Try baro height + `EK3_RNG_USE_HGT` |
| GUIDED commands ignored | Not in GUIDED, no origin, wrong type mask/frame | Check mode, origin, mask bits |
| Video breaks up indoors | Channel clash with home Wi-Fi, antenna orientation | Change channel, lower bitrate, reposition antennas |
| Video lag grows | Buffering in pipeline | `appsink drop=1 max-buffers=1`; HW decode |
| WiFiLink overheating | No airflow on bench | Fan on the bench; shorter bench sessions |
| No MAVLink over the WiFiLink | Telemetry off, TX/RX not crossed, baud mismatch, uplink disabled | Check WiFiLink telemetry config + wfb-ng GS telemetry stream; same baud both ends |
| Drone drifts/yaws on its own when overrides start | Only some RC channels overridden (no receiver → others read as garbage) | Always override all four sticks (`MavLink.rc_sticks`) |
| MTF-01 not detected | mav_id = 1 on 4.5+ | Set mav_id 200 in MicoAssistant |
| Motors hot after short hover | Props too heavy for motors / high hover throttle | Check `MOT_THST_HOVER`; try 3-blade ducted props |
| Gesture false triggers | No command-mode gate / short hold time | Enable command mode; raise hold time/confidence |
| Wrong person targeted | Threshold too low / bad gallery photos | Raise threshold, require 3 frames, better photos |

---

## 15. 3D printing — parametric frame (v0.7.1)

Full details live in `cad/README.md` and `cad/CHANGELOG.md`. Summary:
- **Design method:** parametric code-CAD (`cad/drone_frame.py`, CadQuery). Every dimension is a named parameter; change → rerun → reprint. ~45 fit/clearance/balance checks run on every build, and the build fails if any mesh isn't watertight.
- **Parts:** PETG-CF main plate (centre body, 4 ribbed arms, 3 spokes per motor, radial motor slots, hex nut pockets for the duct and MTF-01 screws, MTF-01 window) · 4 TPU duct rings (2 plain rear, 2 `duct_front` with the lip notched for the 19 mm camera) · PETG-CF top deck · TPU battery pad (±2 mm stop variants) · TPU camera mount (0/10/20°).
- **Built around measured parts:** Lumenier ZIP V2 1404 motors (holes ~9–10 mm across), MicoAir743v2 AIO (25.5 mm, 7.6 mm over parts), MTF-01 (bare board, lenses down through the plate), WiFiLink 2 (16.5 mm with fan), 19.2 × 13.5 mm camera, Tattu 3S 550 (64 × 19 × 21.3 mm).
- **Key numbers:** duct ID 79.5 mm, wheelbase 138.8 mm, 3 mm plate with 8 mm ribs (~457 Hz first mode), deck 35 mm above the plate, printed frame ~60 g (slicer says a few g more), drone ~195 g estimated.
- **Printing:** plate and deck flat face down (ribs/up features up). TPU from an external spool, 20–40 mm/s. Elephant's-foot compensation 0.1–0.2 mm.
