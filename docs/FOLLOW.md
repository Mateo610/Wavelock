# Follow me / go to a person

```
camera (Gazebo / WiFiLink) ─► person detector ─► tracker ─► follow controller ─► arbiter ─► drone
   ground/video                MediaPipe            stable id    yaw + forward      source "follow":
                               EfficientDet-Lite0   per person   speed              clamped, box-checked
```

You start it by voice ("follow me", "go to Andy"), with **Options** on the PS controller, from MCP, or with **f** in the live window. Any **land / hold / stop following / abort / kill / manual (△)**, from any source, stops it straight away.

## Gazebo scenarios: different-looking people

The stock room's people all share one mesh and one texture. `make_people.py` (run by `setup_pablo.sh`) recolours their clothes and writes three test worlds:

```bash
uv run python sim/gazebo/make_people.py                       # once (downloads the actor mesh)
WORLD=scenario_crossing.sdf  bash sim/gazebo/run_gazebo_sitl.sh   # Sam (blue) walks between you and Andy (red)
WORLD=scenario_bookshelf.sdf bash sim/gazebo/run_gazebo_sitl.sh   # Andy walks behind a bookshelf and back
WORLD=scenario_crowd.sdf     bash sim/gazebo/run_gazebo_sitl.sh   # 4 people in 4 colours
uv run python -m ground.follow.live --detect-only             # watch: ids should NOT swap or reset
```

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
- **Tracker:** box overlap (IoU) plus a centre-distance fallback, plus **clothing colours** (below), keeps the *same* person locked when others walk through the frame.
- **Distance:** comes from the drone's **altitude**, not box size. At 1 m altitude the camera (≈70° vertical view, tilted 10° up) cuts off the feet of anyone closer than about 2.2 m, so box height is unreliable exactly at follow distance.
  - **Feet visible:** distance = altitude / tan(angle down to the feet). This doesn't depend on the person's height.
  - **Only the head visible:** distance = (1.7 m − altitude) / tan(angle up to the head).
  - **Neither visible:** too close, so it eases back.
- **Controller:**
  - Turns toward the person (up to 40°/s).
  - Holds 2.0 m (±0.25 m deadband), driving at no more than 0.4 m/s forward or 0.3 m/s back.
  - If the person is more than 25° off-centre, it turns first and doesn't drive forward.
  - The arbiter then clamps speed and keeps the drone in the ±2 m box.
- **Lost:** the drone brakes ("reacquiring") and waits up to **6 s** for the person to come back. The tracker recognises them by their clothes (below). After 6 s it holds. If nobody gives a command within **30 s**, it lands, so it doesn't hover until the battery runs out. Any command in that time (a hold, a move, anything) cancels the landing. If nobody is in view when follow starts, it holds after 3 s.
- **Go to a person:**
  - **Search:** it turns in place to look for the named person.
  - **Arrive:** once found, it approaches and holds once it has been at 2 m, facing them, for 1 s.
  - **Faces only read within about 2 m.** If nobody in view is (or might be) Andy, it **flies up to each unknown person in turn**, nearest first and up to 5 people, to read their face. If they turn out to be Sam, it moves on and keeps turning to look.
  - **Gives up:** after a full circle, it holds.
- **Lock-on:** raise a hand above your head for 1.5 s and the drone follows *you* ([GESTURES.md](GESTURES.md#lock-on-raise-a-hand-at-the-drone)). While idle it keeps tracking everyone in view, so ids show on the dashboard even when nothing is running.
- **Orbit** ("circle around me", "orbit Andy to the left", the dashboard's Orbit button, MCP `orbit`):
  - It circles the person at 2 m while facing them, sliding sideways at 0.25 m/s and turning to match.
  - It finishes after a full circle, or after 60 s.
  - The safety box (±2 m around takeoff) cuts a living-room orbit short. At the edge it turns back and sweeps the other way, so you get an **arc shot**.
  - **Nothing senses obstacles.** Clear the circle before orbiting.
- **"Follow Andy"** follows only the person named Andy, and ignores a bigger stranger in front. Plain "follow me" picks the biggest, most central person.
- **"Is this Andy?"** If a face only *might* be Andy (a match score of 0.35–0.45, under the 0.45 needed to name someone):
  - The drone holds still and asks, with a photo of the person, on the dashboard. You can also say "yes" or "no".
  - **Yes** names that track Andy and it goes to them. **No** means it keeps looking and won't check them again.
  - No answer within 15 s counts as no. **It never approaches a "maybe".**

## Clothes: telling people apart when faces can't

Faces only work up close and face-on. Clothes are visible from every side and much further away. So each person box gets a small **colour signature** of the torso and legs, made from hue/saturation/value histograms of the middle of the box (`ground/follow/appearance.py`). It's cheap, needs no model, and works on any frame. The tracker uses it in two ways:

- **No swaps when people cross.** A detection whose clothes clearly differ from a track's (similarity < 0.55) can't continue that track. With boxes alone, two people crossing *do* swap ids. The unit tests show both.
- **Re-identification.** A person who disappears is remembered for 20 s. Someone who shows up wearing the same clothes (similarity ≥ 0.8, and clearly more like them than anyone else) gets the **old id and name back**. That covers coming back from behind the couch or back into frame. If two people dressed alike both disappear, it doesn't guess.

The signatures are kept in memory for the session only and never saved. They record what someone is wearing today, not who they are.

Same clothes on someone else (a uniform, a couple in matching jackets) will fool it. Faces and the pilot's yes/no are the backstop.

## Tested

**SITL with a virtual camera** (`tests/sitl/test_follow_flight.py`). Virtual people are projected into the camera from the drone's *real* simulated position and heading, so the follow code steers the real flight dynamics. Scored on **ground truth**:

| Scenario | Result |
|---|---|
| Person walks 1.3 m sideways and back | Median distance **2.09 m** (1.79–2.34); person within **4.5°** of centre (max 6.2°) |
| Person disappears | Lost after 1.5 s, braked to **0.02 m/s**, held in GUIDED |
| "Go to Andy": Sam in view, Andy behind-right | Turned to search, skipped Sam, arrived **2.16 m** from Andy, facing him (−2.5°) |
| **Sam walks between the drone and Andy** (hides him ~1.3 s) | Stayed on Andy's track the whole time, never switched to Sam. Andy at 2.10 m, 0.1° off-centre afterwards. |
| **Andy goes behind a bookshelf** (~4 s), Sam in view the whole time | Braked and waited, **re-identified Andy by his clothes** when he came out, same track, never locked onto Sam |
| **Two people in view, Sam raises a hand for 2 s** | Nothing happened until the hand went up. Then it locked onto Sam (not Andy) and held **2.10 m**, 1.6° off-centre. |
| **Orbit Andy, big room (box ±4.5 m)** | Full **360°** around him, distance **1.97–2.24 m**, then held |
| **Orbit Andy, normal ±2 m box** | Turned back at the box edge and swept the other way. Furthest point **1.99 m** from takeoff. |
| **"Go to Andy" with faces readable only within 2.3 m** | Flew up to Sam (3.3 m away) → "that's Sam" → turned, flew up to the next person → Andy → arrived **2.10 m** away, facing him |

The virtual camera now also models clothes, people hiding each other, furniture hiding people, and faces that only read up close and face-on (`ground/follow/virtual.py`).

**Unit tests** cover:
- the distance estimate (feet cut off, several altitudes) and the controller decisions
- tracker identity, crossings with and without clothes information, re-ID, and lookalikes
- the clothing signature on real frames
- reacquire, land-after-lost (and *not* landing when the pilot acted), and checking people
- "Is this Andy?" with yes, no and no answer
- lost/search/arrive, and stop from any source The video pipeline was tested end to end on a real RTP stream at 30 fps.

## Not yet

- **Real person detection** has only run with a stand-in. The MediaPipe model can't download in the cloud workspace, so `--detect-only` on Pablo is its first real test. Gazebo's people are low-detail animated meshes. If the detector misses them, tell me and we'll try EfficientDet-Lite2 or YOLO on the 3090.
- **Names in Gazebo:** names come from the **face gallery** ([FACES.md](FACES.md)), but rendered faces are too low-detail for face recognition. So in Gazebo, the scenario worlds test detection, tracking and re-ID by clothes. Names are tested with the SITL virtual camera, and for real on the webcam and drone footage.
- **Clothing signatures on real video:** the thresholds (0.55 to keep a track, 0.8 to re-identify) are set on synthetic colours with lighting noise. Check them on Gazebo and real footage. Shadows and white balance will lower same-person scores.
- **Camera FOV:** the real WiFiLink lens is 160°, not Gazebo's 103°. Pass `--hfov` once measured, because the distance maths depends on it.
