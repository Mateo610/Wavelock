# Gamepad (PS4 / PS5): manual flying and the kill button

The drone has **no RC receiver**. A PlayStation controller plugged into (or paired with) the ground station is the pilot's hands: manual flying, takeoff, land, hold, and the **motor kill**. It goes through the same station and arbiter as gestures and voice, and it outranks them.

```bash
uv sync --extra gamepad
uv run python -m ground.gamepad.live --show                         # check the controller first
uv run python -m ground.gamepad.live --url tcp:127.0.0.1:5760       # SITL / Gazebo
uv run python -m ground.gamepad.live --url udpin:0.0.0.0:14550      # real drone (wfb-ng MAVLink on Pablo)
```

It runs headless, so plain SSH is fine. Ubuntu supports PS4/PS5 pads out of the box over USB or Bluetooth (`bluetoothctl` → `scan on` → `pair <mac>`; hold PS + Share/Create to enter pairing mode).

## Controls

| Input | Does | Notes |
|---|---|---|
| **L1 + R1 together** | **KILL: motors stop now** | Any mode, any time, even mid-takeoff. The drone falls, so it's a last resort. |
| **Hold ✕ for 1.5 s** | Take off to 1 m | Only when disarmed. Holding it *is* the confirmation step. |
| **○** | Land | Also leaves manual mode. Works during takeoff too: it cancels the climb and lands. |
| **□** | Hold (brake) | Leaves manual mode and switches back to GUIDED. |
| **△** | Manual sticks on/off | On: LOITER. Off: back to GUIDED and brake. |
| **Options** | Follow the person in view on/off | Needs a camera: run `python -m ground.app` or `ground.follow.live` ([FOLLOW.md](FOLLOW.md)). |
| **Hold Create** | Push-to-talk | In `ground.app --mic`, with a mic on Pablo ([APP.md](APP.md)). |
| Left stick ↑↓ | Climb / descend | Centred = hold altitude |
| Left stick ←→ | Yaw | About 50°/s at full stick |
| Right stick | Move forward/back/left/right | Speed request, max about 0.3 m/s. **Let go = it stops and holds position.** |

Sticks only do something in manual mode. While manual is on, the gamepad holds the arbiter's priority lock, so gesture, voice and MCP *moves* are refused. Their **land / hold / abort** still go through.

## Why LOITER and not ALT_HOLD

With no receiver, ArduPilot **freezes stick channels at the last value it received**. If the ground station dies mid-stick, that stick stays held until the GCS failsafe lands the drone 3 s later.
- In ALT_HOLD a frozen stick is a frozen *tilt*, so the drone keeps accelerating.
- In LOITER a frozen stick is a frozen *speed request*, capped at `LOIT_SPEED_MS` (0.5 m/s).

SITL test: full forward stick, then Pablo dies. The drone drifted **~1.1 m** before landing itself.

For the same reason the link **never releases** RC overrides. A released override reads as no-signal garbage (full deflection). Instead it keeps re-sending the current sticks at 4 Hz, centred unless you're flying (`MavLink.rc_sticks`, `neutral_sticks`).

## Safety limits

- **Soft box:** ArduPilot has no XY fence without GPS. The controller removes any stick input that would push further out of the ±2 m session box. Moving back in still works, in any heading.
- **Soft ceiling 1.5 m in manual:** fence avoidance holds LOITER below `FENCE_ALT_MAX − FENCE_MARGIN` (2.5 − 1.0). The hard fence at 2.5 m lands.
- **Controller unplugged or out of Bluetooth range in manual** → hold (GUIDED brake).
- **Drone changes mode on its own** (failsafe, a voice "land") → manual ends and the sticks go back to centre.
- Every kill is logged to `logs/decisions.jsonl`.

## Tested (SITL, no receiver simulated)

`tests/sitl/test_gamepad_flight.py`:
- takeoff by holding ✕
- forward flight, then let go and it holds position (~0.2 m creep / 3 s on flow only)
- climb stops at the 1.5 m soft ceiling
- yaw ~45° in 1 s
- the soft box stops it at the edge
- △ goes back to GUIDED and ○ lands
- kill stops spinning motors in < 1.5 s
- Pablo dies with full stick held: it lands ~1.1 m away
