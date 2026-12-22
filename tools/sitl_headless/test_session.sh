#!/usr/bin/env bash
# test_session.sh — session.sh deletes and recreates its run directory, so it must refuse any
# run name that could point that rm -rf somewhere else. Runs on a throw-away copy of the
# script; nothing is started (a refused name exits before the first process).
set -u
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
fails=0
for name in "" "." ".." "../../precious" "a/../../../precious" "/precious" "-x" "a b"; do
  rm -rf "$T/repo"; mkdir -p "$T/repo/tools/sitl_headless" "$T/repo/precious" "$T/repo/sim_runs/headless/old"
  echo keep > "$T/repo/precious/f"; echo keep > "$T/repo/sim_runs/headless/old/f"
  # Stop right after the rm/mkdir line in case the name is (wrongly) accepted.
  sed '/^RUN="\$REPO/a exit 0' "$HERE/session.sh" > "$T/repo/tools/sitl_headless/session.sh"
  bash "$T/repo/tools/sitl_headless/session.sh" "$name" "0 0 0 0 0 0" "0 0 0 0 0 0" > "$T/out" 2>&1; rc=$?
  if [ $rc -ne 2 ] || [ ! -f "$T/repo/precious/f" ] || [ ! -f "$T/repo/sim_runs/headless/old/f" ]; then
    echo "FAIL name '$name': exit $rc, precious $( [ -f "$T/repo/precious/f" ] && echo kept || echo DELETED ), old run $( [ -f "$T/repo/sim_runs/headless/old/f" ] && echo kept || echo DELETED )"
    fails=$((fails + 1))
  fi
done
bash "$T/repo/tools/sitl_headless/session.sh" "ok_run-1.2" "0 0 0 0 0 0" "0 0 0 0 0 0" > "$T/out" 2>&1
[ -d "$T/repo/sim_runs/headless/ok_run-1.2/px4" ] || { echo "FAIL: a normal name was refused: $(cat "$T/out")"; fails=$((fails + 1)); }
[ $fails -eq 0 ] && echo "session.sh run names: OK"
exit $((fails > 0))
