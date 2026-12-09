#!/usr/bin/env bash
# One-time native setup of Gazebo Harmonic + ArduPilot plugin on Pablo (Ubuntu 22.04/24.04). NO Docker.
#   bash sim/gazebo/setup_pablo.sh
# Safe to re-run: every step skips itself if it's already done.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
AP="${ARDUPILOT:-$HOME/ardupilot}"
APG="${ARDUPILOT_GAZEBO:-$HOME/ardupilot_gazebo}"
say() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

. /etc/os-release
case "$VERSION_CODENAME" in jammy|noble) ;; *) echo "Expected Ubuntu 22.04 (jammy) or 24.04 (noble), got $VERSION_CODENAME"; exit 1;; esac

say "1/5 Gazebo Harmonic (apt, from packages.osrfoundation.org)"
if ! command -v gz >/dev/null || ! gz sim --versions 2>/dev/null | grep -q '^8'; then
  sudo apt-get update && sudo apt-get install -y curl lsb-release gnupg
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $VERSION_CODENAME main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
  sudo apt-get update && sudo apt-get install -y gz-harmonic
else
  echo "already installed: $(gz sim --versions | head -1)"
fi

say "2/5 Build deps for the ArduPilot Gazebo plugin"
sudo apt-get install -y git cmake build-essential libgz-sim8-dev rapidjson-dev libopencv-dev python3-opencv \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-bad \
  gstreamer1.0-plugins-ugly gstreamer1.0-libav gstreamer1.0-gl gstreamer1.0-tools

say "3/5 ArduPilot SITL (Copter-4.7.3) at $AP"
if [ ! -x "$AP/build/sitl/bin/arducopter" ]; then
  [ -d "$AP" ] || git clone --recurse-submodules --branch Copter-4.7.3 https://github.com/ArduPilot/ardupilot.git "$AP"
  (cd "$AP" && Tools/environment_install/install-prereqs-ubuntu.sh -y)
  # shellcheck disable=SC1090
  . "$HOME/.profile" || true
  (cd "$AP" && ./waf configure --board sitl && ./waf copter)
else
  echo "already built: $AP/build/sitl/bin/arducopter"
fi
ARDUPILOT="$AP" bash "$HERE/patch_ardupilot.sh"     # backport: SITL JSON rangefinder fix (4.7.3 bug)

say "4/5 ardupilot_gazebo plugin at $APG"
[ -d "$APG" ] || git clone https://github.com/ArduPilot/ardupilot_gazebo.git "$APG"
export GZ_VERSION=harmonic
cmake -S "$APG" -B "$APG/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build "$APG/build" -j"$(nproc)"

say "5/5 Generate the wavelock_iris model + shell env"
python3 "$HERE/make_model.py" --ardupilot-gazebo "$APG" ${WAVELOCK_CUDA:+--cuda}
python3 "$HERE/make_people.py" || echo "(scenario worlds skipped: run python3 $HERE/make_people.py later)"
ENV_LINE="source $HERE/env.sh"
grep -qxF "$ENV_LINE" "$HOME/.bashrc" || echo "$ENV_LINE" >> "$HOME/.bashrc"

cat <<EOF

Done. Open a NEW terminal (or: source $HERE/env.sh), then:
    bash $HERE/run_gazebo_sitl.sh
First launch downloads the people meshes from Gazebo Fuel (~1 min, cached after that).
EOF
