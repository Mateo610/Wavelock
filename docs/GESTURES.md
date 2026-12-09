# Gesture control

Webcam on the laptop → MediaPipe hand landmarks → rule-based classifier → gesture engine → **safety arbiter** → drone.
These are hand gestures to a webcam. One more gesture is seen by the **drone's own camera**: **raise a hand above your head for 1.5 s to make the drone follow you** (below).

<p align="center"><img src="img/gesture_overlay.png" width="70%" alt="Gesture overlay: command-mode banner, hold progress bar, recognized pose"></p>

## Vocabulary

| Gesture | Hold | Command | Needs command mode |
|---|---|---|---|
| ✋✋ Both palms open | 1.5 s | **Enter command mode** (drone starts listening) | — |
| 👍👍 Both thumbs up | 2.0 s | **Arm + take off** to 1 m (the long hold is the confirmation) | yes |
| ✊ Fist | 1.0 s | **Land** | no — always works |
| ✋ One open palm | 0.6 s | **Hold / stop** | no — always works |
| ☝️ Point left / right | 0.8 s | Move 0.5 m left / right | yes |
| ☝️ Point up / down | 0.8 s | Climb / descend 0.3 m | yes |
| ✌️ V-sign up / down | 0.8 s | Move 0.5 m forward / back | yes |
| 👍 Thumb left / right | 0.8 s | Yaw 45° left / right | yes |

- **Command mode** stays on while you're gesturing and ends 15 s after your hands drop. The banner turns green when it's on.
- **Hold to fire, release to repeat:** each gesture fires once per hold; drop your hand (or change gesture) to fire it again.
- **Directions are yours** (the camera image is mirrored). Default assumes you stand **behind** the drone, so your right is its right. If the drone faces you, run with `--pilot-facing`.
- **Every command still goes through the arbiter**: step limits, safety box, altitude limits, flow-quality gate, and a 0.8 minimum gesture confidence.
- The PS controller's L1+R1 kill always overrides everything.

### Lock-on: raise a hand at the drone

| Gesture | Hold | Command | Seen by |
|---|---|---|---|
| 🙋 One hand above your head | 1.5 s | **Follow me**: the drone locks onto *you*, not whoever is biggest in view | the drone's camera |

- **How it's detected:** MediaPipe PoseLandmarker runs on each person box in the drone camera. It needs a wrist above the head *and* the elbow above the shoulder, so a wave at shoulder height doesn't count.
- **When it works:** only while the drone is flying in GUIDED and nothing else is running. Someone else raising a hand mid-follow doesn't steal the drone.
- **With voice:** saying "follow me" while a hand is up picks that person too.
- **Why a raised arm:** the plan said "both hands to chest", but from 2–4 m away hand shapes are a few pixels. A raised arm changes a person's whole outline.
- **Turning it off:** `--no-wave` on `ground.app`.

## Run it

```bash
pip install -e ".[vision]"                              # mediapipe + opencv

python -m ground.gesture.live                           # dry run: see poses + commands, no drone
python -m ground.gesture.live --url tcp:127.0.0.1:5760  # fly SITL (start sim/run_sitl.sh first)
python -m ground.gesture.live --record data/gestures/s1.jsonl   # save a session (landmarks only, no images)
```
Keys: `q` quit · `l` land · `a` abort. The hand model (`hand_landmarker.task`) downloads to `~/.cache/wavelock/` on first run.

No webcam? Fly the simulator with a scripted hand session:
```bash
python -m ground.gesture.replay --demo --url tcp:127.0.0.1:5760
```

## How the classifier works
- **Finger extended/curled:** compare wrist→fingertip distance with wrist→middle-joint distance (ratio > 1.2 extended, < 1.0 curled). Ratios make it independent of hand size and distance from the camera.
- **Thumb:** thumb-tip distance from the index knuckle in palm lengths (> 0.45 out, < 0.35 tucked). An earlier tip-vs-joint version read thumbs-up as a fist ~10 % of the time under noise; this one doesn't.
- **Direction:** angle of the index finger (point), thumb (thumb), or wrist→fingertips (V-sign), snapped to up/down/left/right; certainty drops toward the 45° boundaries.
- **Safety property (tested):** under landmark noise, misses fall to "no gesture" rather than a wrong gesture (< 1 % wrong in tests).

## Tested
- 31 unit tests on synthetic MediaPipe-format landmarks (all poses × directions, scale/position invariance, noise, hold/latch/dropout/timeout, arbiter integration).
- SITL: a scripted session (command mode → takeoff → right → forward → yaw → climb → land) flies ArduPilot 4.7.3 with every command accepted.
- **Not yet tested:** a real webcam and real hands. That's the next step on a laptop. Record a few sessions with `--record`; they become regression tests.

## Tuning knobs
`ground/gesture/engine.py`: `HOLD_S` (hold times), `EngineConfig` (step sizes, command-mode timeout, `pilot_behind_drone`).
`ground/gesture/classifier.py`: `EXT_RATIO`, `CURL_RATIO`, `THUMB_EXT`, `THUMB_CURL`.
`ground/arbiter/models.py`: `Limits.min_confidence["gesture"]`.
