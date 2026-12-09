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
[ -f "$HERE/models/wavelock_iris/model.sdf" ] || { echo "model missing - run: python3 $HERE/make_model.py"; exit 1; }

PIDS=()
cleanup() { echo; echo "stopping..."; kill "${PIDS[@]}" 2>/dev/null || true; wait 2>/dev/null || true; }
trap cleanup EXIT INT TERM

GZ_ARGS=(-v"${GZ_VERBOSE:-3}" -r "$WORLD")
[ "${HEADLESS:-0}" = "1" ] && GZ_ARGS=(-s --headless-rendering "${GZ_ARGS[@]}")
echo "starting Gazebo: gz sim ${GZ_ARGS[*]}"
gz sim "${GZ_ARGS[@]}" &
PIDS+=($!)

# SITL talks to the ArduPilotPlugin over JSON/UDP 9002. Param order matters: later files win, so our
# indoor file (no GPS, SITL flow + rangefinder, fence, failsafes) overrides the Gazebo iris defaults.
WORK="${SITL_WORKDIR:-/tmp/wavelock-gz-sitl}"
mkdir -p "$WORK"
[ "${WIPE:-1}" = "1" ] && rm -f "$WORK/eeprom.bin"
(cd "$WORK" && exec "$BIN" --model JSON --speedup 1 -I0 --home 40.0,-75.0,0,0 \
  --defaults "$AP/Tools/autotest/default_params/copter.parm,$AP/Tools/autotest/default_params/gazebo-iris.parm,$SIM/sitl_indoor.parm") \
  > "$WORK/sitl.log" 2>&1 &
PIDS+=($!)
echo "SITL started (log: $WORK/sitl.log) - MAVLink on tcp:127.0.0.1:5760"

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
# SITL gets its rangefinder from this Gazebo lidar (no topic = "PreArm: Rangefinder 1: No Data")
if gz topic -l 2>/dev/null | grep -qx "/wavelock/rangefinder"; then
  echo "rangefinder lidar publishing -> SITL rng_1"
else
  echo "WARN: /wavelock/rangefinder missing. Regenerate the model: python3 $HERE/make_model.py"
fi

echo "running. Ctrl+C to stop."
wait -n "${PIDS[@]}"
