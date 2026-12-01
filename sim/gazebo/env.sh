# Environment for Wavelock's Gazebo sim. Sourced from ~/.bashrc by setup_pablo.sh.
_WL_GZ="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_APG="${ARDUPILOT_GAZEBO:-$HOME/ardupilot_gazebo}"
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH="$_APG/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$_WL_GZ/models:$_WL_GZ/worlds:$_APG/models:$_APG/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
unset _WL_GZ _APG
