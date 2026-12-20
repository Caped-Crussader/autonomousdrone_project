#!/usr/bin/env bash
# test_env.sh — `source ros2_ws/env.sh` must give the same, correct environment from bash
# and from zsh (the distrobox starts the user's $SHELL), from any working directory, when
# sourced twice, and must refuse — not guess from the cwd — in other shells.
# Run inside the px4 distrobox:  bash ros2_ws/tests/test_env.sh
set -u
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO="$(cd "${WS}/.." && pwd)"
ENV_SH="${WS}/env.sh"
MODELS="${WS}/src/kipa_sim/models"
fails=0
fail() { echo "FAIL: $*"; fails=$((fails + 1)); }
field() { sed -n "s/^$1=//p" <<<"$2" | tail -1; }

# Sourced twice on purpose (idempotence). Prints what the caller checks.
probe='source "$1"; rc=$?; source "$1"
echo "RC=$rc"; echo "WS=$KIPA_WS"; echo "REPO=$KIPA_REPO"
command -v ros2 >/dev/null && echo "ROS2=ok"
ros2 pkg prefix px4_msgs >/dev/null 2>&1 && echo "PX4MSGS=ok"
if [ -d "$KIPA_WS/install/landing_core" ]; then
  if ros2 pkg prefix landing_core >/dev/null 2>&1; then echo "OVERLAY=ok"; else echo "OVERLAY=missing"; fi
fi
echo "GZ=$GZ_SIM_RESOURCE_PATH"'

for sh in bash zsh; do
  if ! command -v "${sh}" >/dev/null; then fail "${sh} not installed"; continue; fi
  out="$(cd /tmp && "${sh}" -c "${probe}" "${sh}" "${ENV_SH}" 2>&1)"
  [ "$(field RC "${out}")" = 0 ] || fail "${sh}: env.sh returned '$(field RC "${out}")'"
  [ "$(field WS "${out}")" = "${WS}" ] || fail "${sh}: KIPA_WS='$(field WS "${out}")', expected ${WS}"
  [ "$(field REPO "${out}")" = "${REPO}" ] || fail "${sh}: KIPA_REPO='$(field REPO "${out}")', expected ${REPO}"
  [ "$(field ROS2 "${out}")" = ok ] || fail "${sh}: ros2 not on PATH"
  [ "$(field PX4MSGS "${out}")" = ok ] || fail "${sh}: px4_msgs underlay not sourced"
  if [ -d "${WS}/install/landing_core" ]; then
    [ "$(field OVERLAY "${out}")" = ok ] || fail "${sh}: ros2_ws overlay not sourced"
  fi
  gz="$(field GZ "${out}")"
  n="$(tr ':' '\n' <<<"${gz}" | grep -c -x -F "${MODELS}")"
  [ "${n}" = 1 ] || fail "${sh}: kipa_sim models on GZ_SIM_RESOURCE_PATH ${n} times (want 1): ${gz}"
  grep -q 'PX4-Autopilot/Tools/simulation/gz/models' <<<"${gz}" || fail "${sh}: PX4 gz_env.sh not sourced"
  [ "${fails}" -eq 0 ] && echo "ok: ${sh}"
done

# A POSIX sh cannot tell a sourced file its own path: env.sh must refuse loudly.
out="$(cd /tmp && sh -c '. "$1"; echo "RC=$?"' sh "${ENV_SH}" 2>&1)"
rc="$(field RC "${out}")"
[ -n "${rc}" ] && [ "${rc}" != 0 ] || fail "sh: expected a non-zero return, got '${rc}': ${out}"
grep -q 'bash or zsh' <<<"${out}" || fail "sh: expected a 'bash or zsh' message: ${out}"

if [ "${fails}" -gt 0 ]; then
  echo "${fails} check(s) failed"
  exit 1
fi
echo "OK: env.sh works from bash and zsh, refuses sh"
