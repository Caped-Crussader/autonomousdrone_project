#!/usr/bin/env bash
# start_px4.sh — PX4 SITL attached to the x500 in our Gazebo world (plan Task 11).
#
# Usage (inside the px4 distrobox, after start_world.sh):
#   start_px4.sh [--headless]
#     --headless   sets HEADLESS=1, as for `make px4_sitl`. PX4 only looks at it when it starts
#                  Gazebo itself, which it never does here: the GUI belongs to start_world.sh.
# Ctrl-C stops PX4. There is no pxh> prompt; use PX4's command-line clients instead, e.g.
#   ~/Code/PX4-Autopilot/build/px4_sitl_default/bin/px4-commander takeoff
#
# This is `make px4_sitl gz_x500`, with these differences:
#   - PX4 attaches to x500_0 in our world, and home is GEC Goa.
#   - The sim params below are set, then checked once PX4 has booted. Add or change one with
#     PX4_PARAM_<NAME>=<value> in front of the command, e.g. PX4_PARAM_MIS_TAKEOFF_ALT=10.
#   - PX4 runs in a private directory, new for every start: sim_runs/px4/<date>/ (git-ignored),
#     with px4.log and the flight log (log/*/*.ulg). PX4 saves every param change to its
#     working directory. In the PX4 tree that would leak our params, such as the RC-loss
#     exception, into your later `make px4_sitl` runs.
# Environment: PX4_DIR (see env.sh), PX4_RUN_DIR (the private directory), WORLD_TIMEOUT_S (30).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"  # resolves --symlink-install links
die() { echo "start_px4.sh: $*" >&2; exit 1; }

for a in "$@"; do
  case "$a" in
    --headless) export HEADLESS=1 ;;
    *) echo "usage: start_px4.sh [--headless]   (unknown option '$a')" >&2; exit 2 ;;
  esac
done

ENV_SH="${KIPA_WS:-}/env.sh"
[ -f "$ENV_SH" ] || ENV_SH="$SCRIPT_DIR/../../../env.sh"  # source tree: ros2_ws/src/landing_bringup/scripts
[ -f "$ENV_SH" ] || die "cannot find ros2_ws/env.sh (set KIPA_WS)"
set +u  # ROS setup files use unset variables
# shellcheck disable=SC1090
source "$ENV_SH" || die "sourcing $ENV_SH failed"
set -u

PX4_BUILD="$PX4_DIR/build/px4_sitl_default"
[ -x "$PX4_BUILD/bin/px4" ] || die "$PX4_BUILD/bin/px4 not found: run \`make px4_sitl\` once in $PX4_DIR"

export PX4_SIM_MODEL=gz_x500 PX4_GZ_MODEL_NAME=x500_0 GZ_IP=127.0.0.1
export PX4_HOME_LAT=15.42734419 PX4_HOME_LON=73.9815321 PX4_HOME_ALT=121  # GEC Goa

# Sim params (plan, Global Constraints). A value from the caller's environment wins.
export PX4_PARAM_COM_OBL_RC_ACT="${PX4_PARAM_COM_OBL_RC_ACT:-5}"
export PX4_PARAM_COM_OF_LOSS_T="${PX4_PARAM_COM_OF_LOSS_T:-0.5}"
export PX4_PARAM_COM_RC_OVERRIDE="${PX4_PARAM_COM_RC_OVERRIDE:-3}"
export PX4_PARAM_NAV_RCL_ACT="${PX4_PARAM_NAV_RCL_ACT:-2}"
export PX4_PARAM_COM_RCL_EXCEPT="${PX4_PARAM_COM_RCL_EXCEPT:-4}"  # SIM ONLY (no RC here): 0 on hardware
export PX4_PARAM_NAV_DLL_ACT="${PX4_PARAM_NAV_DLL_ACT:-0}"        # fly without QGC; the x500 airframe says 2

# Without a running world PX4 would start a Gazebo of its own, with neither pad nor drone.
world_up() { gz topic -l 2>/dev/null | grep '^/model/x500_0/odometry$' > /dev/null; }
deadline=$((SECONDS + ${WORLD_TIMEOUT_S:-30}))
until world_up; do
  [ "$SECONDS" -lt "$deadline" ] || die "no Gazebo world with x500_0 is running. Start kipa_sim/scripts/start_world.sh first."
  echo "start_px4.sh: waiting for the Gazebo world ..."
  sleep 1
done

RUN_DIR="${PX4_RUN_DIR:-$KIPA_REPO/sim_runs/px4/$(date +%Y-%m-%d_%H-%M-%S)}"
mkdir -p "$RUN_DIR"
LOG="$RUN_DIR/px4.log"

PX4_PID=""
cleanup() {
  [ -n "$PX4_PID" ] || return 0
  kill -INT "$PX4_PID" 2>/dev/null || true
  for _ in $(seq 50); do kill -0 "$PX4_PID" 2>/dev/null || break; sleep 0.1; done
  kill -KILL "$PX4_PID" 2>/dev/null || true
  wait "$PX4_PID" 2>/dev/null || true
  echo "start_px4.sh: PX4 stopped, logs in $RUN_DIR"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

# -d: no pxh> prompt, so PX4 needs no terminal. env: background jobs of a script ignore SIGINT.
# tee -i survives the Ctrl-C, so PX4's last lines are still shown and logged.
env --default-signal=INT "$PX4_BUILD/bin/px4" -d -w "$RUN_DIR" "$PX4_BUILD/etc" > >(tee -i "$LOG") 2>&1 &
PX4_PID=$!

px4_exited() { wait "$PX4_PID" && rc=0 || rc=$?; PX4_PID=""; die "PX4 exited (code $rc) $1, see $LOG"; }
deadline=$((SECONDS + 90))
until grep -q 'home set' "$LOG" 2>/dev/null; do
  kill -0 "$PX4_PID" 2>/dev/null || px4_exited "while booting"
  [ "$SECONDS" -lt "$deadline" ] || die "PX4 did not report 'home set' within 90 s, see $LOG"
  sleep 0.2
done

# Check every param. PX4 drops a PX4_PARAM_* value that equals the firmware default when the
# airframe sets another default (NAV_DLL_ACT: 0, 2), so such a param is set again here.
param() { "$PX4_BUILD/bin/px4-param" "$@"; }
for var in $(compgen -e PX4_PARAM_); do
  name="${var#PX4_PARAM_}"
  param compare -s "$name" "${!var}" > /dev/null && continue
  param set "$name" "${!var}" > /dev/null || true
  param compare -s "$name" "${!var}" > /dev/null ||
    die "param $name is not ${!var}: $(param show "$name" 2>&1 | tail -n 1)"
done

echo "start_px4.sh: PX4 is ready. Params checked: $(compgen -e PX4_PARAM_ | sed 's/^PX4_PARAM_//' | paste -sd' ')"
echo "start_px4.sh: logs in $RUN_DIR. Next: ros2 launch landing_bringup sim.launch.py"
wait "$PX4_PID" && rc=0 || rc=$?
PX4_PID=""
exit "$rc"
