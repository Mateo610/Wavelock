#!/usr/bin/env bash
# Start ArduPilot Copter SITL with the indoor (no-GPS, optical-flow) config.
#   ARDUPILOT=~/ardupilot sim/run_sitl.sh          -> MAVLink on tcp:127.0.0.1:5760
# Build SITL once first:  cd $ARDUPILOT && ./waf configure --board sitl && ./waf copter
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
AP="${ARDUPILOT:-$HOME/ardupilot}"
BIN="$AP/build/sitl/bin/arducopter"
[ -x "$BIN" ] || { echo "SITL binary not found at $BIN (set ARDUPILOT=...)"; exit 1; }
WORK="${SITL_WORKDIR:-/tmp/wavelock-sitl}"
mkdir -p "$WORK" && cd "$WORK"
[ "${WIPE:-1}" = "1" ] && rm -f eeprom.bin            # fresh parameters each run
exec "$BIN" --model quad --speedup "${SPEEDUP:-1}" -I0 \
  --home 40.0,-75.0,0,0 \
  --defaults "$AP/Tools/autotest/default_params/copter.parm,$HERE/sitl_indoor.parm"
