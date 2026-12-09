#!/usr/bin/env bash
# Run every SITL flight file, each against a FRESH SITL (SITL serves one MAVLink TCP client at a time,
# and a fresh EEPROM means every file starts from the same parameters).
#
#   ARDUPILOT=~/ardupilot tests/sitl/run_all.sh            # all files
#   ARDUPILOT=~/ardupilot tests/sitl/run_all.sh follow     # files whose name contains "follow"
#   PYTEST_K="orbit or raise" tests/sitl/run_all.sh follow  # only some tests in those files (pytest -k)
#
# Logs: $SITL_LOGS (default /tmp/wavelock-sitl-logs). Exit code 1 if any file failed.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
AP="${ARDUPILOT:-$HOME/ardupilot}"
PY="${PYTHON:-python3}"
LOGS="${SITL_LOGS:-/tmp/wavelock-sitl-logs}"
FILTER="${1:-}"
KARGS=(); [[ -n "${PYTEST_K:-}" ]] && KARGS=(-k "$PYTEST_K")
BIN="$AP/build/sitl/bin/arducopter"
[ -x "$BIN" ] || { echo "SITL binary not found at $BIN (set ARDUPILOT=...)"; exit 2; }
mkdir -p "$LOGS"

stop_sitl() { pkill -f "$BIN" 2>/dev/null; for _ in $(seq 20); do pgrep -f "$BIN" >/dev/null || return 0; sleep 0.25; done; }
wait_port() { for _ in $(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/5760) 2>/dev/null && return 0; sleep 0.25; done; return 1; }

failed=()
for f in "$ROOT"/tests/sitl/test_*.py; do
  name="$(basename "$f" .py)"
  [[ -n "$FILTER" && "$name" != *"$FILTER"* ]] && continue
  stop_sitl
  echo "=== $name"
  if [[ "$name" == "test_gazebo_json" ]]; then          # starts its own SITL in JSON mode
    WAVELOCK_ARDUPILOT="$AP" "$PY" -m pytest -m sitl -q -s "${KARGS[@]}" "$f" 2>&1 | tee "$LOGS/$name.log"
    rc=${PIPESTATUS[0]}
  else
    ARDUPILOT="$AP" SITL_WORKDIR="$(mktemp -d)" "$ROOT/sim/run_sitl.sh" > "$LOGS/$name.sitl.log" 2>&1 &
    if ! wait_port; then
      echo "SITL didn't open tcp:5760; see $LOGS/$name.sitl.log"; failed+=("$name"); continue
    fi
    WAVELOCK_SITL=tcp:127.0.0.1:5760 "$PY" -m pytest -m sitl -q -s "${KARGS[@]}" "$f" 2>&1 | tee "$LOGS/$name.log"
    rc=${PIPESTATUS[0]}
  fi
  [[ $rc -ne 0 ]] && failed+=("$name")
done
stop_sitl
if (( ${#failed[@]} )); then echo "FAILED: ${failed[*]}"; exit 1; fi
echo "all SITL flights passed"
