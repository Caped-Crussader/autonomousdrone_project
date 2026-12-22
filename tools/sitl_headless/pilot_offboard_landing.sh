#!/usr/bin/env bash
# pilot_offboard_landing.sh [--leave-offboard-at STATE | --carry-and-rearm]
# The QGC stand-in for plan Task 10 Step 3.
#
# Run as session.sh's PILOT_CMD, with landing_offboard_node as its EXTRA_CMD (its log is
# $RUN/extra.log). It drives PX4 with its own client binaries, as a pilot would with QGC:
#   1. `commander takeoff` (altitude: MIS_TAKEOFF_ALT, e.g. PX4_PARAM_MIS_TAKEOFF_ALT=10),
#      and wait for AUTO_LOITER (nav_state 4) at the top;
#   2. `commander mode offboard`: the landing node now flies;
#   3. without options: wait until PX4 disarms (landed), at most LAND_TIMEOUT_S (180 s);
#      with --leave-offboard-at STATE: when the node logs "state -> STATE", switch PX4 out of
#      Offboard as a pilot would. Position mode is tried first; without RC, PX4 may refuse
#      it, which is logged, and then Hold (auto:loiter) is used. Then watch for 15 s.
#      with --carry-and-rearm: after the landing has disarmed PX4, which stays in Offboard,
#      move the drone to world (3, 2) as if carried, let the EKF settle, arm again without
#      leaving Offboard, and watch for 6 s. It must stay within REARM_MAX_M (0.15 m) of where
#      it is, not fly back to where it landed. Then it is force-disarmed.
# Exit code 0 = the expected outcome (disarmed / left Offboard / stayed put), 1 otherwise.
set -u
PX4_BIN="${PX4_DIR:-$HOME/Code/PX4-Autopilot}/build/px4_sitl_default/bin"
NODE_LOG="${NODE_LOG:-$RUN/extra.log}"
LEAVE_STATE=""; CARRY=0
case "${1:-}" in
  --leave-offboard-at) LEAVE_STATE="${2:?state name}" ;;
  --carry-and-rearm) CARRY=1 ;;
esac

field() { "$PX4_BIN/px4-listener" "$1" -n 1 2>/dev/null | awk -v k="$2:" '$1==k {print $2; exit}'; }
say() { echo "[pilot $(date +%T)] $*"; }
local_xyz() { echo "$(field vehicle_local_position x) $(field vehicle_local_position y) $(field vehicle_local_position z)"; }
local_pos() { local p; p=$(local_xyz); echo "local (${p// /, })"; }
# Largest distance (m) between the first "x y z" line on stdin and the later ones.
max_moved() { awk 'NR==1 {x=$1; y=$2; z=$3; next} {d=sqrt(($1-x)^2+($2-y)^2+($3-z)^2); if (d>m) m=d} END {printf "%.2f", m}'; }
carry_and_rearm() {
  say "nav_state $(field vehicle_status nav_state) after the landing, $(local_pos); carrying the drone to world (3, 2)"
  gz service -s /world/kipa_landing/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req 'name: "x500_0", position: {x: 3, y: 2, z: 0}'
  sleep 15
  local track p moved
  track=$(local_xyz)
  say "EKF settled at local (${track// /, }); commander arm, nav_state $(field vehicle_status nav_state)"
  "$PX4_BIN/px4-commander" arm
  for i in 1 2 3 4 5 6; do
    sleep 1; p=$(local_xyz); track+=$'\n'$p
    say "armed+${i}s: arming_state $(field vehicle_status arming_state), local (${p// /, })"
  done
  moved=$(max_moved <<< "$track")
  # PX4's Land mode may not disarm a drone that is already on the ground (its land detector
  # wants steady low throttle), so end the test with a forced disarm.
  "$PX4_BIN/px4-commander" mode auto:loiter; "$PX4_BIN/px4-commander" disarm -f
  say "moved ${moved} m in 6 s after arming (limit ${REARM_MAX_M:-0.15} m)"
  awk -v m="$moved" -v lim="${REARM_MAX_M:-0.15}" 'BEGIN {exit !(m < lim)}'
}

say "waiting for PX4 to be ready (local position valid)"
for _ in $(seq 60); do [ "$(field vehicle_local_position xy_valid)" = "True" ] && break; sleep 1; done
sleep 3
say "commander takeoff (MIS_TAKEOFF_ALT: $("$PX4_BIN/px4-param" show MIS_TAKEOFF_ALT 2>/dev/null | awk '/MIS_TAKEOFF_ALT/ {print $NF}'))"
"$PX4_BIN/px4-commander" takeoff
for _ in $(seq 90); do
  sleep 1
  [ "$(field vehicle_status arming_state)" = "2" ] && [ "$(field vehicle_status nav_state)" = "4" ] && break
done
say "after takeoff: nav_state $(field vehicle_status nav_state), local z $(field vehicle_local_position z)"
sleep 2
say "commander mode offboard"
"$PX4_BIN/px4-commander" mode offboard
sleep 2
say "nav_state $(field vehicle_status nav_state) (14 = Offboard)"

if [ -z "$LEAVE_STATE" ]; then
  for _ in $(seq "${LAND_TIMEOUT_S:-180}"); do
    sleep 1
    if [ "$(field vehicle_status arming_state)" != "2" ]; then
      say "disarmed"
      if [ $CARRY = 1 ]; then carry_and_rearm; exit $?; fi
      exit 0
    fi
  done
  say "TIMEOUT: still armed after ${LAND_TIMEOUT_S:-180} s"; exit 1
fi

say "waiting for the landing node to reach $LEAVE_STATE"
for _ in $(seq 240); do grep -q "state -> $LEAVE_STATE" "$NODE_LOG" 2>/dev/null && break; sleep 0.5; done
grep -q "state -> $LEAVE_STATE" "$NODE_LOG" || { say "node never reached $LEAVE_STATE"; exit 1; }
say "node in $LEAVE_STATE: commander mode posctl (a pilot switching to Position)"
"$PX4_BIN/px4-commander" mode posctl
sleep 2
NAV=$(field vehicle_status nav_state)
say "after posctl: nav_state $NAV (2 = Position, 14 = still Offboard)"
if [ "$NAV" = "14" ]; then
  say "Position mode refused (no RC in SITL): commander mode auto:loiter (Hold) instead"
  "$PX4_BIN/px4-commander" mode auto:loiter
  sleep 2
  say "after auto:loiter: nav_state $(field vehicle_status nav_state) (4 = Hold)"
fi
for i in 1 2 3; do sleep 5; say "t+$((5 * i)) s: nav_state $(field vehicle_status nav_state), local z $(field vehicle_local_position z), armed $(field vehicle_status arming_state)"; done
[ "$(field vehicle_status nav_state)" != "14" ] && exit 0 || exit 1
