#!/usr/bin/env bash
# Apply Wavelock's ArduPilot SITL patches and rebuild. Safe to re-run.
#   bash sim/gazebo/patch_ardupilot.sh
#
# 0001: ArduPilot 4.7.3's SITL JSON backend checks the wrong bits for rng_1..rng_6 (bits 7-12 instead
#       of 10-15), so a rangefinder sent by the Gazebo plugin is silently dropped ->
#       "PreArm: Rangefinder 1: No Data" and every takeoff refused. Fixed upstream in master
#       (loop uses RNG_1 << i); this backports that one-line fix.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
AP="${ARDUPILOT:-$HOME/ardupilot}"
[ -d "$AP/.git" ] || { echo "ArduPilot checkout not found at $AP (set ARDUPILOT=...)"; exit 1; }

changed=0
for p in "$HERE"/patches/*.patch; do
  name="$(basename "$p")"
  if git -C "$AP" apply --reverse --check "$p" 2>/dev/null; then
    echo "already applied: $name"
  elif git -C "$AP" apply --check "$p" 2>/dev/null; then
    git -C "$AP" apply "$p"
    echo "applied: $name"
    changed=1
  else
    echo "ERROR: $name doesn't apply to $AP (different ArduPilot version?)"; exit 1
  fi
done

if [ "$changed" = 1 ] || [ "${FORCE_BUILD:-0}" = 1 ]; then
  echo "rebuilding SITL copter..."
  [ -d "$AP/build/sitl" ] || (cd "$AP" && ./waf configure --board sitl)    # fresh checkout: configure first
  (cd "$AP" && ./waf copter)
fi
echo "ArduPilot SITL is patched."
