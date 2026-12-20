# ros2_ws/env.sh — environment for the simulation workspace.
#
# Usage (inside the px4 distrobox, from any directory, in bash OR zsh):
#   source <repo>/ros2_ws/env.sh
#
# Sources, in order (setup.bash or setup.zsh, matching your shell):
#   1. ROS 2 Jazzy                      (/opt/ros/jazzy/setup.<sh>)
#   2. the px4_msgs underlay            ($WS_PX4/install/setup.<sh>)
#   3. PX4's Gazebo variables           ($PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh)
#   4. this workspace, if built         (ros2_ws/install/setup.<sh>)
# and appends ros2_ws/src/kipa_sim/models to GZ_SIM_RESOURCE_PATH.
#
# This file is *sourced*, so it never calls `exit` or `set -e`: on error it
# prints a message and `return`s non-zero, leaving the caller's shell alive.
# Test: bash ros2_ws/tests/test_env.sh

# Find this file's own path. bash and zsh can tell a sourced file where it is; a POSIX sh
# cannot, so refuse there instead of guessing from the current directory. The eval keeps
# each shell's syntax away from the other shells' parsers.
if [ -n "${BASH_VERSION:-}" ]; then
  eval '_kipa_env_file="${BASH_SOURCE[0]}"'
  _kipa_sh=bash
elif [ -n "${ZSH_VERSION:-}" ]; then
  eval '_kipa_env_file="${(%):-%x}"'
  _kipa_sh=zsh
else
  echo "env.sh: source this file from bash or zsh (this shell cannot tell a sourced file its path)." >&2
  return 1 2>/dev/null || exit 1
fi

# Resolve the repo from this file's location (works when sourced from anywhere).
_kipa_env_dir="$(cd "$(dirname "${_kipa_env_file}")" && pwd)"
export KIPA_REPO="$(cd "${_kipa_env_dir}/.." && pwd)"
export KIPA_WS="${_kipa_env_dir}"
unset _kipa_env_dir _kipa_env_file

export PX4_DIR="${PX4_DIR:-$HOME/Code/PX4-Autopilot}"
export WS_PX4="${WS_PX4:-$HOME/Code/ws_px4}"

_kipa_gz_env="${PX4_DIR}/build/px4_sitl_default/rootfs/gz_env.sh"
if [ ! -f "${_kipa_gz_env}" ]; then
  echo "env.sh: ${_kipa_gz_env} not found." >&2
  echo "env.sh: run \`make px4_sitl\` once in ${PX4_DIR} to generate it." >&2
  unset _kipa_gz_env _kipa_sh
  return 1
fi
if [ ! -f "/opt/ros/jazzy/setup.${_kipa_sh}" ]; then
  echo "env.sh: /opt/ros/jazzy/setup.${_kipa_sh} not found. Are you inside the px4 distrobox?" >&2
  unset _kipa_gz_env _kipa_sh
  return 1
fi
if [ ! -f "${WS_PX4}/install/setup.${_kipa_sh}" ]; then
  echo "env.sh: ${WS_PX4}/install/setup.${_kipa_sh} not found (build px4_msgs in ${WS_PX4} first)." >&2
  unset _kipa_gz_env _kipa_sh
  return 1
fi

# shellcheck disable=SC1090
source "/opt/ros/jazzy/setup.${_kipa_sh}"
# shellcheck disable=SC1090
source "${WS_PX4}/install/setup.${_kipa_sh}"
# gz_env.sh appends PX4's models/worlds to GZ_SIM_RESOURCE_PATH and sets the
# server config (IMU, NavSat, ... systems). Source it before adding our path.
# It is plain `export` lines, so bash and zsh both read it.
# shellcheck disable=SC1090
source "${_kipa_gz_env}"
unset _kipa_gz_env

if [ -f "${KIPA_WS}/install/setup.${_kipa_sh}" ]; then
  # shellcheck disable=SC1090
  source "${KIPA_WS}/install/setup.${_kipa_sh}"
fi
unset _kipa_sh

# Repo models (kipa_pad, ...) — appended once, even if env.sh is sourced twice.
_kipa_models="${KIPA_WS}/src/kipa_sim/models"
case ":${GZ_SIM_RESOURCE_PATH}:" in
  *":${_kipa_models}:"*) ;;
  *) export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH}:${_kipa_models}" ;;
esac
unset _kipa_models

return 0 2>/dev/null || true
