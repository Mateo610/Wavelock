#!/usr/bin/env bash
# Gazebo room + ArduPilot SITL (same indoor params as sim/run_sitl.sh) + camera stream, one command.
#   bash sim/gazebo/run_gazebo_sitl.sh              # with the Gazebo window (needs a desktop / NoMachine)
#   HEADLESS=1 bash sim/gazebo/run_gazebo_sitl.sh   # no window (plain SSH is fine)
#
# Then, exactly like the plain-SITL setup:
#   MAVLink:  tcp:127.0.0.1:5760   (python -m ground.cli, gesture/voice/MCP all connect here)
#   Video:    UDP 5600, RTP H.264  (python -m ground.video.view, or the gst-launch line in README.md)
# Ctrl+C stops everything.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SIM="$(dirname "$HERE")"
AP="${ARDUPILOT:-$HOME/ardupilot}"
BIN="$AP/build/sitl/bin/arducopter"
WORLD="${WORLD:-wavelock_room.sdf}"
# shellcheck disable=SC1091
source "$HERE/env.sh"

[ -x "$BIN" ] || { echo "SITL not built at $BIN - run sim/gazebo/setup_pablo.sh"; exit 1; }
if ! grep -q "RNG_1 << i" "$AP/libraries/SITL/SIM_JSON.cpp"; then
  echo "ArduPilot isn't patched (SITL would drop the Gazebo rangefinder -> 'Rangefinder 1: No Data')."
  echo "Run once:  bash $HERE/patch_ardupilot.sh"
  exit 1
fi
[ -f "$HERE/models/wavelock_iris/model.sdf" ] || { echo "model missing - run: python3 $HERE/make_model.py"; exit 1; }

# The scenario worlds (scenario_crossing / _bookshelf / _crowd) are generated, not in git: make them now.
if [ ! -f "$HERE/worlds/$WORLD" ] && [[ "$WORLD" == scenario_* ]]; then
  echo "$WORLD not generated yet - running make_people.py (downloads the actor mesh once)..."
  if command -v uv >/dev/null; then (cd "$SIM/.." && uv run python "$HERE/make_people.py") || true
  else python3 "$HERE/make_people.py" || true; fi
fi
if [ ! -f "$HERE/worlds/$WORLD" ]; then
  echo "No world called $WORLD. Available:"; (cd "$HERE/worlds" && ls -1 ./*.sdf | sed 's|^\./|  |')
  exit 1                     # (gz would otherwise try to download it from Fuel and quit)
fi

PIDS=()
PREVIEW_PID=""
cleanup() {
  echo; echo "stopping..."
  # SITL ignores SIGTERM, so a plain kill leaves arducopter holding port 5760.
  if [ -n "$PREVIEW_PID" ]; then
    pkill -INT -P "$PREVIEW_PID" 2>/dev/null || true
    kill -INT "$PREVIEW_PID" 2>/dev/null || true
  fi
  kill -INT "${PIDS[@]}" 2>/dev/null || true
  for _ in 1 2 3 4 5 6 7 8; do
    alive=0
    for p in "${PIDS[@]}" ${PREVIEW_PID:+$PREVIEW_PID}; do
      kill -0 "$p" 2>/dev/null && alive=1
    done
    [ "$alive" = 0 ] && break
    sleep 0.25
  done
  if [ -n "$PREVIEW_PID" ]; then
    pkill -TERM -P "$PREVIEW_PID" 2>/dev/null || true
    kill -TERM "$PREVIEW_PID" 2>/dev/null || true
  fi
  kill -TERM "${PIDS[@]}" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

GZ_ARGS=(-v"${GZ_VERBOSE:-3}" -r "$WORLD")
[ "${HEADLESS:-0}" = "1" ] && GZ_ARGS=(-s --headless-rendering "${GZ_ARGS[@]}")
echo "starting Gazebo: gz sim ${GZ_ARGS[*]}"
gz sim "${GZ_ARGS[@]}" &
PIDS+=($!)
sleep 3
kill -0 "${PIDS[0]}" 2>/dev/null || { echo "Gazebo exited right away - see the messages above"; exit 1; }

# SITL talks to the ArduPilotPlugin over JSON/UDP 9002. Param order matters: later files win.
# copter.parm (SITL basics) -> sitl_indoor.parm (no GPS, flow + rangefinder, fence, failsafes) ->
# gazebo.parm (frame + simulated compass). The rangefinder comes from the Gazebo lidar (rng_1); flow is simulated by SITL.
WORK="${SITL_WORKDIR:-/tmp/wavelock-gz-sitl}"
mkdir -p "$WORK"
[ "${WIPE:-1}" = "1" ] && rm -f "$WORK/eeprom.bin"
(cd "$WORK" && exec "$BIN" --model JSON --speedup 1 -I0 --home 40.0,-75.0,0,0 \
  --defaults "$AP/Tools/autotest/default_params/copter.parm,$SIM/sitl_indoor.parm,$HERE/gazebo.parm") \
  > "$WORK/sitl.log" 2>&1 &
PIDS+=($!)
echo "SITL started (log: $WORK/sitl.log) - MAVLink on tcp:127.0.0.1:5760"

# Small desktop window: Arducam plus the sign the gesture program is reading.
# It does not take the MAVLink port (ground.app / the gamepad still can).
# GESTURE_PREVIEW=0 skips it. GESTURE_URL=tcp:127.0.0.1:5760 makes this window fly the sim.
if [ "${GESTURE_PREVIEW:-1}" = "1" ] && [ "${HEADLESS:-0}" != "1" ] && [ -n "${DISPLAY:-}" ]; then
  ROOT="$(dirname "$SIM")"
  if pgrep -f "python -m ground.gesture.live" >/dev/null; then
    echo "hand window already running, leaving the existing Arducam window in place"
  else
    PREVIEW_ARGS=(--camera auto)
    if [ -n "${GESTURE_URL:-}" ]; then
      if ss -tn "sport = :5760" | grep -q ESTAB; then
        echo "hand window: 5760 already has a client, showing the camera only"
      else
        PREVIEW_ARGS+=(--url "$GESTURE_URL")
        echo "hand window will fly $GESTURE_URL (don't also start ground.app)"
      fi
    else
      echo "hand window: Arducam preview (palm / fist / two fingers). Set GESTURE_URL=tcp:127.0.0.1:5760 to fly from it."
    fi
    (cd "$ROOT" && exec uv run python -m ground.gesture.live "${PREVIEW_ARGS[@]}") &
    PREVIEW_PID=$!
  fi
elif [ "${GESTURE_PREVIEW:-1}" = "1" ] && [ "${HEADLESS:-0}" != "1" ]; then
  echo "hand window skipped (no DISPLAY)"
fi

CAM_TOPIC="/world/${WORLD%.sdf}/model/wavelock_iris/link/fpv_camera_link/sensor/camera/image"
for _ in $(seq 1 60); do
  if gz topic -l 2>/dev/null | grep -qx "$CAM_TOPIC"; then
    gz topic -t "$CAM_TOPIC/enable_streaming" -m gz.msgs.Boolean -p "data: 1"
    echo "camera streaming -> UDP 5600 (H.264)"
    break
  fi
  sleep 1
done
gz topic -l 2>/dev/null | grep -qx "$CAM_TOPIC" || echo "WARN: camera topic $CAM_TOPIC never appeared"
# Third-person GUI camera: sit behind and above the drone and follow it as it flies.
if [ "${HEADLESS:-0}" != "1" ] && [ -n "${DISPLAY:-}" ]; then
  for _ in $(seq 1 20); do
    if gz topic -l 2>/dev/null | grep -qx "/gui/track"; then
      gz topic -t /gui/track -m gz.msgs.CameraTrack -p \
        'track_mode: FOLLOW, follow_target: {name: "wavelock_iris", type: MODEL}, follow_offset: {x: -3.5, y: 0.0, z: 1.6}, follow_pgain: 0.8' \
        >/dev/null
      echo "3rd-person camera following wavelock_iris"
      break
    fi
    sleep 0.5
  done
fi
# SITL gets its rangefinder from this Gazebo lidar (no topic = "PreArm: Rangefinder 1: No Data")
if gz topic -l 2>/dev/null | grep -qx "/wavelock/rangefinder"; then
  echo "rangefinder lidar publishing -> SITL rng_1"
else
  echo "WARN: /wavelock/rangefinder missing. Regenerate the model: python3 $HERE/make_model.py"
fi

echo "running. Ctrl+C to stop."
wait -n "${PIDS[@]}"
