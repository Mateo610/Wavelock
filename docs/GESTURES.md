# Gesture control

Webcam on the laptop → MediaPipe hand landmarks → rule-based classifier → gesture engine → **safety arbiter** → drone.
These are hand gestures to a webcam. One more gesture is seen by the **drone's own camera**: **raise a hand above your head for 1.5 s to make the drone follow you** (below).

<p align="center"><img src="img/gesture_overlay.png" width="70%" alt="Gesture overlay: command-mode banner, hold progress bar, recognized pose"></p>

## Vocabulary

The Arducam on Pablo is the gesture camera (`--gestures auto` / `python -m ground.gesture.live`).

| Gesture | Hold | Command |
|---|---|---|
| ✋ Open palm, or fingers up while the drone is on the ground | 2.0 s | **Arm + take off** to 1 m (the hold is the confirmation). Climb and descend stay off until it is flying. |
| ✊ Closed fist | 1.0 s | **Kill** — motors stop immediately |
| ☝️ 1 finger up / down / left / right | 0.8 s, then hold | Keep moving that way at 25% speed until the finger goes down |
| ✌️ 2 fingers up / down / left / right | 0.8 s, then hold | Keep moving that way at 50% speed |
| 3 fingers up / down / left / right | 0.8 s, then hold | Keep moving that way at 75% speed |
| 4 fingers up / down / left / right | 0.8 s, then hold | Keep moving that way at 100% speed (2.5 m/s in Gazebo) |
| Both palms up, each holding 1–4 fingers | 0.8 s, then hold | Keep moving **forward**. Each hand is that side's power: more fingers on the left yaw left, more on the right yaw right. |
| Both backs of the hands up, each holding 1–4 fingers | 0.8 s, then hold | Keep moving **back**, with the same left/right finger split for yaw. |
| ☝️ Index finger up, traced in a circle | one finger circle | One full circle at the current altitude, matching the finger's direction. The hand can stop; the drone finishes the lap, then holds. |

- **Takeoff comes first.** While the drone is not running, fingers up or an open palm take off. Steer up and steer down work only after it is flying.
- **Steer until you put the fingers down:** after the 0.8 s start hold, the drone keeps moving while the pose stays up. Drop the hand to stop. Takeoff and kill still fire once per hold.
- **A fist wins.** If one hand is a fist, that is a kill even if the other hand is a palm or a steer. For 1.8 s after a steer ends, a fist is ignored so putting the fingers down does not kill the motors.
- **Directions are yours** (the camera image is mirrored). Default assumes you stand **behind** the drone, so your right is its right. If the drone faces you, run with `--pilot-facing`.
- **Steer commands still go through the arbiter**: step limits, safety box, altitude limits, and the flow-quality gate. A steer that would leave the box is shortened to the remaining room. The hold counts as confirmation, so a correctly read steer is not refused for a low score. Kill bypasses the arbiter, the same way L1+R1 does.
- **Speed level is the finger count:** in Gazebo, 1 finger = 0.625 m/s, 2 = 1.25 m/s, 3 = 1.875 m/s, 4 = 2.50 m/s. Two-hand forward/back uses the average of the two hands. One finger of difference yaws 15°/s. The real drone stays capped at 0.5 m/s.
- The first frame from this Arducam was upside down, so the Arducam is rotated 180° unless you pass `--rotate 0`.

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
uv sync --extra vision                                  # mediapipe + opencv

uv run python -m ground.gesture.live                    # dry run on the Arducam
uv run python -m ground.gesture.live --url tcp:127.0.0.1:5760   # fly SITL / Gazebo
uv run python -m ground.app --url tcp:127.0.0.1:5760 --gestures auto
```
Keys: `q` quit · `l` land · `a` abort. The hand model (`hand_landmarker.task`) downloads to `~/.cache/wavelock/` on first run.

No webcam? Fly the simulator with a scripted hand session:
```bash
python -m ground.gesture.replay --demo --url tcp:127.0.0.1:5760
```

## How the classifier works
- **Finger extended/curled:** compare wrist→fingertip distance with wrist→middle-joint distance (ratio > 1.12 extended, < 1.05 curled). A half-folded unused finger still counts as down for steer. Ratios make it independent of hand size and distance from the camera.
- **Thumb:** thumb-tip distance from the index knuckle in palm lengths (> 0.45 out, < 0.35 tucked). An earlier tip-vs-joint version read thumbs-up as a fist ~10 % of the time under noise; this one doesn't.
- **Direction:** angle of the index finger, thumb, or wrist→fingertips, snapped to up/down/left/right; certainty drops toward the 45° boundaries. Both palms pointing up means forward. Both backs of the hands pointing up means reverse.
- **Palm vs back:** knuckle winding plus MediaPipe handedness. An open palm takes off only when the palm faces the camera.
- **Speed level:** the number of extended index/middle/ring/pinky fingers. Four fingers plus a thumb is still an open palm (takeoff) when the palm faces the camera.
- **Safety property (tested):** under landmark noise, misses fall to "no gesture" rather than a wrong gesture (< 1 % wrong in tests).

## Tested
- 31 unit tests on synthetic MediaPipe-format landmarks (all poses × directions, scale/position invariance, noise, hold/latch/dropout/timeout, arbiter integration).
- SITL: a scripted session (open palm → 2-finger right → left → up → down → fist) flies ArduPilot 4.7.3 with every command accepted, then the fist kills the motors.
- **Not yet tested:** a real webcam and real hands. That's the next step on a laptop. Record a few sessions with `--record`; they become regression tests.

## Tuning knobs
`ground/gesture/engine.py`: `HOLD_S` (hold times), `EngineConfig` (step sizes, `pilot_behind_drone`).
`ground/gesture/classifier.py`: `EXT_RATIO`, `CURL_RATIO`, `THUMB_EXT`, `THUMB_CURL`.
`ground/arbiter/models.py`: `Limits.min_confidence["gesture"]`.
