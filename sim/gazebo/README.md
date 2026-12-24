# Gazebo 3D sim: start here

This is the 3D version of our simulator: a 24 × 24 m living room with furniture and three animated people. A quadcopter flies there with a **fixed forward camera**, mounted where the WiFiLink 2 camera will be on the real drone. It runs the same ArduPilot firmware and the same indoor sensors as `sim/run_sitl.sh` (no GPS, optical flow + rangefinder). Gazebo play is faster: 2.5 m/s and 5 m/s², against the real drone's 0.5 m/s indoor cap. The camera streams to **UDP 5600**, the same port the real drone's video will use.

Everything runs **natively on Pablo** (Ubuntu, RTX 3090). **No Docker.**

> **"Gazebo needs the Docker engine"?** Only if you try to run it *on a Mac*. Gazebo is built for Ubuntu, so Mac guides wrap it in a Docker Linux container, and on a Mac that container gets no GPU. We skip all of that: Gazebo runs directly on Pablo, and the Mac is just a screen and keyboard for it.

---

## For the Mac: one-time setup (about 15 min)

| What | Why | Get it |
|---|---|---|
| **Tailscale** | Lets the Mac reach Pablo from anywhere, with no port forwarding | tailscale.com/download. Sign into the same tailnet Pablo is on (Matt invites you). |
| **VS Code + "Remote - SSH" extension** | Edit code and run terminals *on Pablo* as if they were local | code.visualstudio.com, then Extensions → "Remote - SSH" |
| **NoMachine** | Shows Pablo's desktop, so you can see the Gazebo 3D window | nomachine.com (install on both Mac and Pablo) |

1. Matt gives you a user account on Pablo. Test it from Mac Terminal: `ssh <you>@pablo` (Tailscale MagicDNS name) or `ssh <you>@100.x.y.z`.
2. VS Code: **Cmd+Shift+P → "Remote-SSH: Connect to Host" → `<you>@pablo`**. Then open the folder `~/wavelock`. Every terminal you open in VS Code now runs on Pablo.
3. NoMachine: add a connection to `pablo` (or its 100.x IP), port 4000, and log in with your Pablo account.

## On Pablo: one-time install (Matt, or anyone with sudo, about 20–40 min)

```bash
cd ~/wavelock && git pull
bash sim/gazebo/setup_pablo.sh
```

The script installs Gazebo Harmonic (from apt), builds ArduPilot SITL Copter-4.7.3 (skipped if it is already built), builds the ArduPilot Gazebo plugin, generates our drone model, and adds the environment to `~/.bashrc`. It is safe to re-run. To make the NVIDIA GPU encode the camera video, use `WAVELOCK_CUDA=1 bash sim/gazebo/setup_pablo.sh`.

## Run it

Open a terminal inside the **NoMachine** desktop (so the 3D window has somewhere to appear):

```bash
cd ~/wavelock
bash sim/gazebo/run_gazebo_sitl.sh          # room + SITL + camera stream + a small Arducam window
```

Then, from a VS Code terminal (also on Pablo), fly it exactly like the plain simulator:

```bash
uv run python -m ground.cli --url tcp:127.0.0.1:5760                  # scripted demo flight
uv run python -m ground.voice.live --text --url tcp:127.0.0.1:5760    # type commands: "take off", "yes", "forward 1 meter"
uv run python -m ground.video.view                                    # the drone's camera (needs: uv sync --extra vision)
uv run python -m ground.gamepad.live --url tcp:127.0.0.1:5760         # fly it with a PS4/PS5 pad (uv sync --extra gamepad)
```

Other ways to run it:
- **No desktop at all** (plain SSH): `HEADLESS=1 bash sim/gazebo/run_gazebo_sitl.sh`. Everything still works except the 3D window, and you can still watch the camera stream.
- Quick camera check without Python: `gst-launch-1.0 udpsrc port=5600 caps='application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264' ! rtph264depay ! avdec_h264 ! videoconvert ! autovideosink sync=false`

### Camera video straight to the Mac (optional)

The stream goes to Pablo itself by default. To send it to the Mac instead, run this on Pablo:

```bash
python3 sim/gazebo/make_model.py --udp-host <mac's 100.x Tailscale IP>
```

Then, on the Mac: `pip install -e ".[vision]" && python -m ground.video.view`.

---

## What's in here

| File | What it does |
|---|---|
| `setup_pablo.sh` | One-time native install (Gazebo Harmonic, plugin, SITL, environment) |
| `run_gazebo_sitl.sh` | Starts Gazebo, then ArduPilot SITL (`--model JSON`, our indoor params), turns on the camera stream, and sets the 3D view to a third-person camera that follows the drone |
| `env.sh` | `GZ_SIM_*` paths so Gazebo can find the plugin, our model and our world |
| `make_model.py` | Generates `models/wavelock_iris` from ArduPilot's `iris_with_gimbal`, with the gimbal removed and a fixed 10°-up FPV camera added (1280×720, 30 fps, about 103° FOV). It is generated rather than committed because the plugin's models are LGPL and this repo is MIT. |
| `worlds/wavelock_room.sdf` | The room. The drone starts at the centre facing +Y, toward the people. **andy_walking** walks a loop near the couch, **sam_standing** stands still and talks, and **jo_walking** paces along the west wall. |

**Physics vs sensors.** Gazebo handles the physics, and ArduPilot's SITL sensors still provide optical flow and the rangefinder. Real Gazebo flow and lidar sensors would be a later step.

## Test scenarios with different-looking people

The stock room's three people share one mesh and one texture, so the tracker can't tell them apart by clothes. `python3 make_people.py` makes coloured copies (red, blue, green, yellow) and writes `worlds/scenario_crossing.sdf`, `scenario_bookshelf.sdf` and `scenario_crowd.sdf`. `setup_pablo.sh` runs it. Use one with `WORLD=scenario_crossing.sdf bash run_gazebo_sitl.sh`. See [docs/FOLLOW.md](../../docs/FOLLOW.md).

## When something breaks

| Symptom | Fix |
|---|---|
| `Unable to find uri[model://wavelock_iris]` | `source sim/gazebo/env.sh` (or open a new terminal), then check that `models/wavelock_iris/model.sdf` exists. If it doesn't, run `make_model.py`. |
| Drone sits there and SITL log says `No JSON sensor message received` | Gazebo isn't running, or it's paused. The script starts it with `-r` (run). In the GUI, press ▶. |
| People don't show up | Their meshes download from Gazebo Fuel on the first run, which needs internet. Watch the terminal. |
| 3D window is very slow in NoMachine | Pablo has no monitor plugged in, so it renders in software. An HDMI dummy plug (about $8) gives the 3090 a real display. |
| `camera topic ... never appeared` | Run `gz topic -l \| grep camera` and compare the topic name with `CAM_TOPIC` in the run script. |
| `PreArm: Rangefinder 1: No Data` / takeoff refused "no rangefinder data" | Two causes, both fixed: (1) ArduPilot 4.7.3 drops the Gazebo rangefinder (SITL JSON bug, fixed upstream): `bash sim/gazebo/patch_ardupilot.sh` once; the run script refuses to start until it's patched. (2) Old drone model without the downward lidar: `python3 sim/gazebo/make_model.py`. The run script should print `rangefinder lidar publishing`. |
| `PreArm: Accels inconsistent` for the first ~10–30 s | Normal: ArduPilot needs the IMUs to agree for 10 s after boot. The ground code waits for pre-arm OK. Only a problem if it never clears. |
| Arming refused | The same pre-arm rules apply as in plain SITL. Wait for `prearm ok` (about 20 s after boot). Takeoff climbs in ALT_HOLD first. See [docs/decisions/0001](../../docs/decisions/0001-flow-only-takeoff.md). |
| `Arm: Compass 1 not healthy` | Copter 4.7.3 refuses to arm without a healthy compass unless the EKF is fusing a non-compass yaw source. Gazebo needs the simulated magnetometer: `sim/gazebo/gazebo.parm` sets `COMPASS_ENABLE 1`. Restart `run_gazebo_sitl.sh` after pulling that file. The real drone stays compass-less. |

## Git: pull before you push

```bash
git pull            # always first
# ...work...
git add -p && git commit -m "what you changed"
git push
```

`main` is shared. If `git push` is rejected, `git pull` again, then push.
