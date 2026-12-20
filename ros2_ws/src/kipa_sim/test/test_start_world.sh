#!/usr/bin/env bash
# test_start_world.sh — start_world.sh renders the world into a PRIVATE location and hands
# it to `gz sim`. `gz` is replaced by an exported bash function (functions win over PATH,
# and ROS's setup puts its own gz first on PATH), so no Gazebo is started.
# Usage: test_start_world.sh <kipa_sim source dir>
set -u
PKG="${1:?usage: test_start_world.sh <kipa_sim source dir>}"
SCRIPT="${PKG}/scripts/start_world.sh"
TEMPLATE="${PKG}/worlds/kipa_landing.sdf.in"
fails=0
fail() { echo "FAIL: $*"; fails=$((fails + 1)); }

# Fake gz: report the world path, its directory's mode/owner, and whether poses were rendered.
gz() {
  local f="${*: -1}"
  echo "FAKE_GZ_WORLD ${f}"
  echo "FAKE_GZ_DIR $(stat -c '%a %U' "$(dirname "${f}")")"
  grep -q '<pose>1 2 0.04 0 0 0.5</pose>' "${f}" && echo "FAKE_GZ_PAD_OK"
  grep -q '<pose>6 4 0 0 0 0.7</pose>' "${f}" && echo "FAKE_GZ_DRONE_OK"
  return 0
}
export -f gz

run() { bash "${SCRIPT}" "${TEMPLATE}" "1 2 0.04 0 0 0.5" "6 4 0 0 0 0.7" 2>&1; }
field() { sed -n "s/^$1 //p" <<<"$2" | tail -1; }
me="$(id -un)"

check_private_render() {  # $1 = label, $2 = output, $3 = rc
  [ "$3" -eq 0 ] || fail "$1: exit $3: $2"
  local p d
  p="$(field FAKE_GZ_WORLD "$2")"
  d="$(field FAKE_GZ_DIR "$2")"
  [ -n "${p}" ] || { fail "$1: gz sim was not called with a world file: $2"; return; }
  case "${p}" in /tmp/kipa_worlds/*) fail "$1: predictable shared path ${p}" ;; esac
  [ "${d}" = "700 ${me}" ] || fail "$1: world dir must be 700 and owned by ${me}, got '${d}'"
  grep -q FAKE_GZ_PAD_OK <<<"$2" || fail "$1: pad pose not rendered"
  grep -q FAKE_GZ_DRONE_OK <<<"$2" || fail "$1: drone pose not rendered"
}

# 1) XDG_RUNTIME_DIR unset -> private temp dir, never /tmp/kipa_worlds.
out="$(env -u XDG_RUNTIME_DIR bash -c "$(declare -f run field); SCRIPT='${SCRIPT}' TEMPLATE='${TEMPLATE}' run")"; rc=$?
check_private_render "XDG unset" "${out}" "${rc}"

# 2) XDG_RUNTIME_DIR not usable (missing) -> same private fallback.
out="$(XDG_RUNTIME_DIR=/nonexistent/kipa_test run)"; rc=$?
check_private_render "XDG missing" "${out}" "${rc}"

# 3) A usable XDG_RUNTIME_DIR keeps the documented location <XDG>/kipa_worlds/<name>.sdf.
xdg="$(mktemp -d)"
chmod 700 "${xdg}"
out="$(XDG_RUNTIME_DIR="${xdg}" run)"; rc=$?
[ "${rc}" -eq 0 ] || fail "XDG set: exit ${rc}: ${out}"
[ "$(field FAKE_GZ_WORLD "${out}")" = "${xdg}/kipa_worlds/kipa_landing.sdf" ] ||
  fail "XDG set: expected ${xdg}/kipa_worlds/kipa_landing.sdf, got '$(field FAKE_GZ_WORLD "${out}")'"
rm -rf "${xdg}"

# 4) A malformed pose is refused before gz is started.
out="$(bash "${SCRIPT}" "${TEMPLATE}" "1 2 bad" 2>&1)"; rc=$?
[ "${rc}" -eq 2 ] || fail "bad pose: expected exit 2, got ${rc}"
grep -q FAKE_GZ_WORLD <<<"${out}" && fail "bad pose: gz must not be started"

if [ "${fails}" -gt 0 ]; then
  echo "${fails} check(s) failed"
  exit 1
fi
echo "OK: start_world.sh renders privately"
