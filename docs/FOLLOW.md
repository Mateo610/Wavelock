# Follow me / go to a person

```
camera (Gazebo / WiFiLink) ─► person detector ─► tracker ─► follow controller ─► arbiter ─► drone
   ground/video                MediaPipe            stable id    yaw + forward      source "follow":
                               EfficientDet-Lite0   per person   speed              clamped, box-checked
```

You start it by voice ("follow me", "go to Andy"), with **Options** on the PS controller, from MCP, or with **f** in the live window. Any **land / hold / stop following / abort / kill / manual (△)**, from any source, stops it straight away.

## Try it in Gazebo (Pablo)

```bash
git pull && uv sync --extra vision --extra gamepad
bash sim/gazebo/run_gazebo_sitl.sh                                   # terminal 1
uv run python -m ground.follow.live --detect-only                    # terminal 2, step 1: boxes on people?
uv run python -m ground.follow.live --url tcp:127.0.0.1:5760         # step 2: fly + follow
```

The window needs a desktop (NoMachine or the monitor). Over plain SSH, add `--no-window`.

1. Hold **✕** to take off. Turn with the controller (△ for manual, then back to △) until a person is in view.
2. Press **Options**. The target's box turns green and the drone turns to face them, then holds about 2 m away. Press **Options** again to stop.
3. **andy_walking** circles near the couch, which makes him a good test target.

The detector model downloads once on first run (`~/.cache/wavelock`).

## How it works

- **Detector:** MediaPipe ObjectDetector, COCO "person", on the CPU. Only the newest frame is processed, so detection never builds up lag.
- **Tracker:** IoU plus centre-distance matching keeps the *same* person locked when others walk through the frame.
- **Distance:** comes from the drone's **altitude**, not box size. At 1 m altitude the camera (≈70° vertical view, tilted 10° up) cuts off the feet of anyone closer than about 2.2 m, so box height is unreliable exactly at follow distance.
  - **Feet visible:** distance = altitude / tan(angle down to the feet). This doesn't depend on the person's height.
  - **Only the head visible:** distance = (1.7 m − altitude) / tan(angle up to the head).
  - **Neither visible:** too close, so it eases back.
- **Controller:**
  - Turns toward the person (up to 40°/s).
  - Holds 2.0 m (±0.25 m deadband), driving at no more than 0.4 m/s forward or 0.3 m/s back.
  - If the person is more than 25° off-centre, it turns first and doesn't drive forward.
  - The arbiter then clamps speed and keeps the drone in the ±2 m box.
- **Lost:** after 1.5 s without the target the drone brakes, then holds. If nobody is in view when follow starts, it holds after 3 s.
- **Go to a person:** it turns in place to search. Once the named person is found it approaches them and holds once it has been at 2 m, facing them, for 1 s. If it turns a full circle without finding them, it holds.

## Tested

**SITL with a virtual camera** (`tests/sitl/test_follow_flight.py`). Virtual people are projected into the camera from the drone's *real* simulated position and heading, so the follow code steers the real flight dynamics. Scored on **ground truth**:

| Scenario | Result |
|---|---|
| Person walks 1.3 m sideways and back | Median distance **2.09 m** (1.79–2.34); person within **4.5°** of centre (max 6.2°) |
| Person disappears | Lost after 1.5 s, braked to **0.02 m/s**, held in GUIDED |
| "Go to Andy": Sam in view, Andy behind-right | Turned to search, skipped Sam, arrived **2.16 m** from Andy, facing him (−2.5°) |

**Unit tests** cover the distance estimate (feet cut off, several altitudes), the controller decisions, tracker identity, lost/search/arrive, and stop from any source. The video pipeline was tested end to end on a real RTP stream at 30 fps.

## Not yet

- **Real person detection** has only run with a stand-in. The MediaPipe model can't download in the cloud workspace, so `--detect-only` on Pablo is its first real test. Gazebo's people are low-detail animated meshes. If the detector misses them, tell me and we'll try EfficientDet-Lite2 or YOLO on the 3090.
- **"Follow Andy"** follows only the person the face gallery named Andy, and ignores a bigger stranger in front. Plain "follow me" picks the biggest, most central person.
- **"Go to Andy":** names come from the **face gallery** ([FACES.md](FACES.md)), with `--goto andy` + **Options**. In Gazebo all three people share one mesh, so faces can't tell them apart there. `goto_person` is flight-tested in SITL with the virtual camera's ground-truth names.
- **Camera FOV:** the real WiFiLink lens is 160°, not Gazebo's 103°. Pass `--hfov` once measured, because the distance maths depends on it.
