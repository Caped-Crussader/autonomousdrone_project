#!/usr/bin/env bash
# test_start_px4.sh — start_px4.sh against a stand-in PX4 tree (PX4_DIR) and a stand-in `gz`,
# so neither PX4 nor Gazebo runs and ~/Code/PX4-Autopilot is not touched.
# The stand-in px4 behaves like the real rcS where it matters here: PX4_PARAM_* values are
# applied at boot, but NAV_DLL_ACT stays 2 (the airframe default); "home set" comes last.
# The cases are independent and run at the same time.
# Usage: test_start_px4.sh <landing_bringup source dir>   (in the px4 distrobox)
set -u
PKG="${1:?usage: test_start_px4.sh <landing_bringup source dir>}"
SCRIPT="$PKG/scripts/start_px4.sh"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
fail() { echo "FAIL: $*"; }

BIN="$T/px4/build/px4_sitl_default/bin"
mkdir -p "$BIN" "$T/px4/build/px4_sitl_default/etc" "$T/px4/build/px4_sitl_default/rootfs"
echo ': # stand-in' > "$T/px4/build/px4_sitl_default/rootfs/gz_env.sh"
cat > "$BIN/px4" <<'P'
#!/usr/bin/env bash
echo $$ > "$FAKE/pid"; echo "$*" > "$FAKE/args"; env > "$FAKE/env"; mkdir -p "$FAKE/params"
while IFS='=' read -r k v; do echo "$v" > "$FAKE/params/${k#PX4_PARAM_}"; done < <(env | grep '^PX4_PARAM_')
echo 2 > "$FAKE/params/NAV_DLL_ACT"
trap 'echo "PX4 Exiting..."; touch "$FAKE/stopped"; exit 0' INT TERM
[ -n "${FAKE_DIES:-}" ] && { echo "ERROR [init] boom"; exit 3; }
sleep 0.5; touch "$FAKE/booted"; echo "INFO  [tone_alarm] home set"
while :; do sleep 0.1; done
P
cat > "$BIN/px4-param" <<'P'
#!/usr/bin/env bash
[ -e "$FAKE/booted" ] || { echo "px4-param $* before home set" >> "$FAKE/early"; exit 1; }
cmd=$1; shift; while [ "${1#-}" != "$1" ]; do shift; done
case $cmd in
  set)     [ "$1" = "${FAKE_STUCK:-}" ] || echo "$2" > "$FAKE/params/$1" ;;
  show)    echo "x + $1 [1,2] : $(cat "$FAKE/params/$1" 2>/dev/null)" ;;
  compare) [ -e "$FAKE/params/$1" ] && awk -v a="$(cat "$FAKE/params/$1")" -v b="$2" 'BEGIN {exit !(a == b)}' ;;
  *)       exit 1 ;;
esac
P
chmod +x "$BIN/px4" "$BIN/px4-param"
gz() { [ -n "${FAKE_NO_WORLD:-}" ] || printf '%s\n' /clock /model/x500_0/odometry; }
export -f gz
export PX4_DIR="$T/px4"

# start [VAR=VALUE...] [-- script args]: runs the script in the background, in its own group.
start() {
  export FAKE="$T/$CASE"; mkdir "$FAKE"; OUT="$FAKE/out"
  local e=(); while [ $# -gt 0 ] && [ "$1" != "--" ]; do e+=("$1"); shift; done; [ $# -gt 0 ] && shift
  # A background job of this script ignores Ctrl-C (SIGINT) unless it is restored.
  setsid env --default-signal=INT PX4_RUN_DIR="$FAKE/run" "${e[@]}" bash "$SCRIPT" "$@" > "$OUT" 2>&1 &
  PID=$!
}
ready() { for _ in $(seq 300); do grep -q 'PX4 is ready' "$OUT" && return 0; kill -0 "$PID" 2>/dev/null || return 1; sleep 0.1; done; return 1; }
finish() { local w; ( sleep 40; kill -KILL -- "-$PID" ) 2>/dev/null & w=$!; wait "$PID"; RC=$?; kill "$w" 2>/dev/null; }
param() { cat "$FAKE/params/$1" 2>/dev/null; }
has_env() { grep -qx "$1" "$FAKE/env" || fail "$CASE: PX4 was not started with $1"; }
px4_gone() { ! kill -0 "$(cat "$FAKE/pid")" 2>/dev/null; }
tree() { ( cd "$T/px4" && find . -type f -exec md5sum {} + | sort ); }

case_normal_then_ctrl_c() {
  start
  ready || fail "$CASE: never became ready: $(cat "$OUT")"
  for v in PX4_SIM_MODEL=gz_x500 PX4_GZ_MODEL_NAME=x500_0 PX4_HOME_LAT=15.42734419 PX4_HOME_LON=73.9815321 PX4_HOME_ALT=121 \
           PX4_PARAM_COM_OBL_RC_ACT=5 PX4_PARAM_COM_OF_LOSS_T=0.5 PX4_PARAM_COM_RC_OVERRIDE=3 PX4_PARAM_NAV_RCL_ACT=2 \
           PX4_PARAM_COM_RCL_EXCEPT=4; do has_env "$v"; done
  [ "$(param NAV_DLL_ACT)" = 0 ] || fail "$CASE: NAV_DLL_ACT is '$(param NAV_DLL_ACT)', want 0"
  [ -e "$FAKE/early" ] && fail "$CASE: $(cat "$FAKE/early")"
  grep -q -- "-d -w $FAKE/run " "$FAKE/args" || fail "$CASE: PX4 must run as a daemon in the private dir, got: $(cat "$FAKE/args")"
  grep -q '^HEADLESS=' "$FAKE/env" && fail "$CASE: HEADLESS must not be set"
  kill -INT -- "-$PID"; finish
  [ "$RC" = 130 ] || fail "$CASE: exit $RC, want 130"
  { [ -e "$FAKE/stopped" ] && px4_gone; } || fail "$CASE: PX4 was not stopped cleanly"
}
case_sigterm_stops_px4() {  # e.g. from a scenario runner
  start; ready || fail "$CASE: never became ready"
  kill -TERM "$PID"; finish
  { [ -e "$FAKE/stopped" ] && px4_gone; } || fail "$CASE: PX4 was not stopped"
}
case_own_params_and_headless() {  # PX4_PARAM_* from the caller win and are passed on
  start PX4_PARAM_COM_RCL_EXCEPT=0 PX4_PARAM_MIS_TAKEOFF_ALT=10 -- --headless
  ready || fail "$CASE: never became ready: $(cat "$OUT")"
  has_env PX4_PARAM_COM_RCL_EXCEPT=0; has_env PX4_PARAM_MIS_TAKEOFF_ALT=10; has_env HEADLESS=1
  kill -INT -- "-$PID"; finish
}
case_param_that_does_not_take() {  # an error now, not a surprise in flight
  start FAKE_STUCK=NAV_DLL_ACT; finish
  [ "$RC" = 1 ] || fail "$CASE: exit $RC, want 1"
  grep -q 'NAV_DLL_ACT is not 0' "$OUT" || fail "$CASE: the message must name the param: $(cat "$OUT")"
  px4_gone || fail "$CASE: PX4 left running"
}
case_px4_dies_at_boot() {  # reported at once (not after the 90 s boot timeout), with its output
  start FAKE_DIES=1; finish
  [ "$RC" = 1 ] || fail "$CASE: exit $RC, want 1 (137 = took over 40 s)"
  grep -q 'boom' "$OUT" || fail "$CASE: PX4's output is missing: $(cat "$OUT")"
}
case_no_world() {  # PX4 would start a Gazebo of its own: refuse instead
  start FAKE_NO_WORLD=1 WORLD_TIMEOUT_S=1; finish
  [ "$RC" = 1 ] || fail "$CASE: exit $RC, want 1"
  grep -q 'start_world.sh' "$OUT" || fail "$CASE: the message must say what to start: $(cat "$OUT")"
  [ -e "$FAKE/args" ] && fail "$CASE: PX4 must not be started"
}
case_unknown_option() { start -- --gui; finish; [ "$RC" = 2 ] || fail "$CASE: exit $RC, want 2"; }
case_px4_not_built() {
  cp -r "$T/px4" "$T/unbuilt"; rm "$T/unbuilt/build/px4_sitl_default/bin/px4"
  start PX4_DIR="$T/unbuilt"; finish
  { [ "$RC" = 1 ] && grep -q 'make px4_sitl' "$OUT"; } || fail "$CASE: exit $RC: $(cat "$OUT")"
}

before="$(tree)"
cases="$(compgen -A function case_)"
for CASE in $cases; do ( "$CASE"; echo "ran" ) > "$T/$CASE.result" 2>&1 & done
wait
[ "$(tree)" = "$before" ] || echo "FAIL: the PX4 tree was modified" > "$T/tree.result"
for CASE in $cases; do tail -n 1 "$T/$CASE.result" | grep -qx ran || echo "FAIL: $CASE did not finish" >> "$T/$CASE.result"; done
if grep -h -A5 FAIL "$T"/*.result; then exit 1; fi
echo "start_px4.sh: OK ($(wc -w <<< "$cases") cases)"
