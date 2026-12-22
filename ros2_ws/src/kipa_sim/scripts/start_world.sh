#!/usr/bin/env bash
# start_world.sh — render a kipa_sim world template and start the Gazebo server (plan Task 8).
#
# Usage (inside the px4 distrobox):
#   start_world.sh [WORLD_TEMPLATE] [PAD_POSE] [DRONE_POSE] [--gui]
#     WORLD_TEMPLATE  default: <kipa_sim>/worlds/kipa_landing.sdf.in
#     PAD_POSE        "x y z roll pitch yaw" (Gazebo ENU), default "0 0 0.15 0 0 0":
#                     z is the top of the board, 0.15 m when the pad stands on its wheels
#     DRONE_POSE      default "6 4 0.24 0 0 0"
#     --gui           also start the Gazebo GUI client (gz sim -g)
#
# Then attach PX4 to the drone the world contains:
#   cd ~/Code/PX4-Autopilot && PX4_GZ_MODEL_NAME=x500_0 make px4_sitl gz_x500
# PX4 prints "gazebo already running world: kipa_landing" and attaches.
#
# The rendered world goes to $XDG_RUNTIME_DIR/kipa_worlds/<name>.sdf (private, per user), or,
# if XDG_RUNTIME_DIR is unusable, to a fresh private mktemp dir that is removed on exit.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"  # resolves --symlink-install links
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

GUI=0
ARGS=()
for a in "$@"; do
  if [ "$a" = "--gui" ]; then GUI=1; else ARGS+=("$a"); fi
done
TEMPLATE="${ARGS[0]:-${PKG_DIR}/worlds/kipa_landing.sdf.in}"
PAD_POSE="${ARGS[1]:-0 0 0.15 0 0 0}"
DRONE_POSE="${ARGS[2]:-6 4 0.24 0 0 0}"

pose_ok() { [[ "$1" =~ ^[[:space:]]*(-?[0-9.]+[[:space:]]+){5}-?[0-9.]+[[:space:]]*$ ]]; }
pose_ok "${PAD_POSE}"   || { echo "start_world.sh: PAD_POSE must be 6 numbers, got '${PAD_POSE}'" >&2; exit 2; }
pose_ok "${DRONE_POSE}" || { echo "start_world.sh: DRONE_POSE must be 6 numbers, got '${DRONE_POSE}'" >&2; exit 2; }
[ -f "${TEMPLATE}" ] || { echo "start_world.sh: template not found: ${TEMPLATE}" >&2; exit 2; }

# Environment: Jazzy, px4_msgs, PX4 gz_env.sh (server.config!), repo models path.
# env.sh is written for being sourced (no set -e inside), so relax -u around it.
ENV_SH="${KIPA_WS:-}/env.sh"
if [ ! -f "${ENV_SH}" ]; then
  # Source tree: <repo>/ros2_ws/src/kipa_sim/scripts -> <repo>/ros2_ws/env.sh
  ENV_SH="$(cd "${PKG_DIR}/../.." 2>/dev/null && pwd)/env.sh"
fi
[ -f "${ENV_SH}" ] || { echo "start_world.sh: cannot find ros2_ws/env.sh (set KIPA_WS)" >&2; exit 2; }
set +u
# shellcheck disable=SC1090
source "${ENV_SH}" || { echo "start_world.sh: sourcing ${ENV_SH} failed" >&2; exit 2; }
set -u

NAME="$(basename "${TEMPLATE}")"
NAME="${NAME%.in}"
NAME="${NAME%.sdf}"
# Where the rendered world goes: the per-user runtime dir (private, mode 0700) when it is
# usable, otherwise a fresh private temp dir that is removed on exit. Never a predictable
# shared path such as /tmp/kipa_worlds, which another local user could pre-create.
GUI_PID=""
CLEANUP_DIR=""
cleanup() {
  if [ -n "${GUI_PID}" ]; then kill "${GUI_PID}" 2>/dev/null || true; fi
  if [ -n "${CLEANUP_DIR}" ]; then rm -rf "${CLEANUP_DIR}"; fi
}
trap cleanup EXIT
if [ -n "${XDG_RUNTIME_DIR:-}" ] && [ -d "${XDG_RUNTIME_DIR}" ] && [ -O "${XDG_RUNTIME_DIR}" ]; then
  OUT_DIR="${XDG_RUNTIME_DIR}/kipa_worlds"
  mkdir -p -m 700 "${OUT_DIR}"
else
  OUT_DIR="$(mktemp -d "${TMPDIR:-/tmp}/kipa_worlds.XXXXXX")"
  CLEANUP_DIR="${OUT_DIR}"
fi
OUT="${OUT_DIR}/${NAME}.sdf"
sed -e "s|@PAD_POSE@|${PAD_POSE}|g" -e "s|@DRONE_POSE@|${DRONE_POSE}|g" "${TEMPLATE}" > "${OUT}"
if grep -q '@[A-Z_]*@' "${OUT}"; then
  echo "start_world.sh: unreplaced placeholder in ${OUT}" >&2
  exit 2
fi

echo "start_world.sh: world ${NAME} -> ${OUT}"
echo "start_world.sh: pad '${PAD_POSE}', drone '${DRONE_POSE}'"
if [ "${GUI}" = 1 ]; then
  gz sim -g >/dev/null 2>&1 &
  GUI_PID=$!
fi
gz sim --verbose="${GZ_VERBOSE:-1}" -r -s "${OUT}"
