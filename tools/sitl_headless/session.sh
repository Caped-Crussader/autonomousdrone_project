#!/usr/bin/env bash
# session.sh NAME "DRONE_POSE" "PAD_POSE" [fake_kipa.launch.py args...] [-- fly_pattern.py args...]
#
# One headless SITL session, run INSIDE the px4 distrobox. It is the reference tooling Claude
# used on branch sima for plan Tasks 9-10 (no QGC, no terminal at pxh>). Task 11's
# start_px4.sh / sim.launch.py and Task 12's run_scenario.py are the real versions.
#
#   1. Gazebo world: ros2_ws/src/kipa_sim/scripts/start_world.sh "" PAD_POSE DRONE_POSE
#   2. PX4 SITL attached to x500_0, run as `px4 -d -w <run dir>/px4`: a PRIVATE working dir,
#      so params, dataman and logs never touch ~/Code/PX4-Autopilot/build/.../rootfs
#      (runtime `param set` would otherwise be autosaved there). Sim PX4_PARAM_* from the
#      plan; NAV_DLL_ACT 0 set at runtime (the env var cannot set a firmware default).
#   3. MicroXRCEAgent udp4 -p 8888
#   4. ros2 launch kipa_sim fake_kipa.launch.py pad_pose:=PAD_POSE [args]
#   5. ros2 bag record (BAG_TOPICS) -> <run dir>/bag
#   6. optional: EXTRA_CMD (background), e.g. the landing node
#   7. the pilot, in the foreground: PILOT_CMD if set, else fly_pattern.py [args] if given,
#      else just wait HOLD_S seconds
# Everything runs in its own process group and is stopped (SIGINT, then SIGKILL) on exit.
# Output: <repo>/sim_runs/headless/NAME/ (git-ignored): *.log, params.log, bag/, px4/.
#
# Example (Task 9 Step 2):
#   distrobox enter px4 -- env HZ_AFTER=hover_1m tools/sitl_headless/session.sh step2 \
#       "0 0 0.17 0 0 0" "0 0 0.15 0 0 0" -- --pattern step2
set -u
REPO="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/Code/PX4-Autopilot}"
[ $# -ge 3 ] || { echo "usage: $0 NAME DRONE_POSE PAD_POSE [launch args] [-- fly args]" >&2; exit 2; }
NAME=$1; DRONE=$2; PAD=$3; shift 3
# NAME becomes a directory that is deleted and recreated below, so it must be a plain name.
[[ "$NAME" =~ ^[A-Za-z0-9_][A-Za-z0-9._-]*$ ]] || {
  echo "session.sh: run name must be letters, digits, . _ - (got '$NAME')" >&2; exit 2; }
LAUNCH_ARGS=(); while [ $# -gt 0 ] && [ "$1" != "--" ]; do LAUNCH_ARGS+=("$1"); shift; done; [ $# -gt 0 ] && shift
FLY_ARGS=("$@")
RUN="$REPO/sim_runs/headless/$NAME"; rm -rf "$RUN"; mkdir -p "$RUN/px4"
set +u; cd "$REPO" && source ros2_ws/env.sh >/dev/null || { echo "session.sh: cannot load ros2_ws/env.sh" >&2; exit 1; }; set -u
export ROS_LOG_DIR="$RUN/roslog" RUN

PGIDS=(); NAMES=()
# Background jobs of a non-interactive shell start with SIGINT ignored; restore it so that
# the SIGINT in cleanup() lets ros2 launch / rosbag2 / PX4 shut down cleanly.
start() { local n=$1; shift; setsid env --default-signal=INT,QUIT bash -c 'exec "$@"' _ "$@" > "$RUN/$n.log" 2>&1 &
          PGIDS+=($!); NAMES+=("$n"); echo "$n $!" >> "$RUN/pids"; }
cleanup() {
  for ((i=${#PGIDS[@]}-1; i>=0; i--)); do kill -INT -- -"${PGIDS[i]}" 2>/dev/null; sleep 1; done
  sleep 3
  for p in "${PGIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
  echo "session $NAME: stopped ${NAMES[*]}"
}
trap cleanup EXIT
waitfor() { for ((i=0;i<$3*2;i++)); do grep -q "$2" "$1" 2>/dev/null && return 0; sleep 0.5; done
            echo "TIMEOUT: '$2' not in $1"; tail -5 "$1"; return 1; }

start world ros2_ws/src/kipa_sim/scripts/start_world.sh "" "$PAD" "$DRONE"
for i in $(seq 60); do gz topic -l 2>/dev/null | grep -q '^/model/x500_0/odometry$' && break; sleep 1; done
start px4 env PX4_SIM_MODEL=gz_x500 GZ_IP=127.0.0.1 PX4_GZ_MODEL_NAME=x500_0 \
  PX4_HOME_LAT=15.42734419 PX4_HOME_LON=73.9815321 PX4_HOME_ALT=121 \
  PX4_PARAM_COM_OBL_RC_ACT=5 PX4_PARAM_COM_OF_LOSS_T=0.5 PX4_PARAM_COM_RC_OVERRIDE=3 \
  PX4_PARAM_NAV_RCL_ACT=2 PX4_PARAM_COM_RCL_EXCEPT=4 ${PX4_EXTRA_ENV:-} \
  "$PX4_DIR/build/px4_sitl_default/bin/px4" -d -w "$RUN/px4" "$PX4_DIR/build/px4_sitl_default/etc"
waitfor "$RUN/px4.log" "home set" 90 || exit 1
gz topic -l > "$RUN/gz_topics.txt" 2>&1
P="$PX4_DIR/build/px4_sitl_default/bin/px4-param"
"$P" set NAV_DLL_ACT 0 > "$RUN/params.log" 2>&1
for p in NAV_DLL_ACT COM_RCL_EXCEPT COM_OF_LOSS_T COM_OBL_RC_ACT COM_RC_OVERRIDE NAV_RCL_ACT ${PX4_SHOW_PARAMS:-}; do
  "$P" show "$p" >> "$RUN/params.log" 2>&1
done
start agent MicroXRCEAgent udp4 -p 8888
for i in $(seq 30); do ros2 topic list 2>/dev/null | grep -q vehicle_status_v1 && break; sleep 1; done
start fake ros2 launch kipa_sim fake_kipa.launch.py pad_pose:="$PAD" "${LAUNCH_ARGS[@]}"
waitfor "$RUN/fake.log" "fake Kipa:" 30 || exit 1
# shellcheck disable=SC2086
start bag ros2 bag record -o "$RUN/bag" ${BAG_TOPICS:-/falcon/pose6dof /falcon/relative_angles /falcon/status \
  /kipa_sim/fault_active /sim/truth/drone_odom /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v1}
if [ -n "${EXTRA_CMD:-}" ]; then start extra bash -c "$EXTRA_CMD"; fi
sleep 3
if [ -n "${PILOT_CMD:-}" ]; then
  bash -c "$PILOT_CMD" > "$RUN/pilot.log" 2>&1; echo "pilot exit code $?" | tee -a "$RUN/pilot.log"
elif [ ${#FLY_ARGS[@]} -gt 0 ]; then
  start fly ros2 run kipa_sim fly_pattern.py "${FLY_ARGS[@]}" --log "$RUN/segments.csv" --ros-args -p use_sim_time:=true
  FLY_PID=${PGIDS[-1]}
  if [ -n "${HZ_AFTER:-}" ]; then
    waitfor "$RUN/fly.log" "$HZ_AFTER" 120 && sleep 5 && timeout 12 ros2 topic hz /falcon/pose6dof > "$RUN/hz.log" 2>&1
  fi
  wait "$FLY_PID"; echo "flier exit code $?" | tee -a "$RUN/fly.log"
else
  sleep "${HOLD_S:-30}"
fi
sleep 2
