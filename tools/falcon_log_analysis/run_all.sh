#!/usr/bin/env bash
# Re-runs the Raw/falcon_log.bin fact-check behind
# docs/reviews/2026-12-03-fact-check-process-and-review.md.
#
# Usage:  tools/falcon_log_analysis/run_all.sh [path/to/log.bin] [path/to/raw_csv_dir]
#         OUT=/some/dir tools/falcon_log_analysis/run_all.sh      # choose output dir
#         CSV_ONLY=1 OUT=/some/dir tools/falcon_log_analysis/run_all.sh none path/to/csv_dir
#             CSVs only (e.g. kipa_sim fake_kipa_node csv_dir output, plan Task 9): runs
#             steps 03-08 and skips 01-02 and 09-15, which need the .bin and the SDK.
#
# Never writes to Raw/: the SDK replay runs on a copy of the .bin.
# Everything (replay binary, callback CSVs, intermediate .npy/.pkl, step logs)
# goes to $OUT, default tools/falcon_log_analysis/out/ (git-ignored, ~100 MB).
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
SDK="$REPO/SDK/sixdof_falcon_2026_03_08/sixdof_falcon_2026_03_08"
BIN="${1:-$REPO/Raw/falcon_log.bin}"
CSV="${2:-$REPO/Raw/raw_csv}"
OUT="${OUT:-$HERE/out}"
CSV_ONLY="${CSV_ONLY:-0}"

# The steps run from $HERE, so make relative paths absolute first.
abspath() { case "$1" in /*) printf '%s\n' "$1" ;; *) printf '%s\n' "$PWD/$1" ;; esac; }
CSV=$(abspath "$CSV"); OUT=$(abspath "$OUT")
[ "$CSV_ONLY" = 1 ] || BIN=$(abspath "$BIN")

mkdir -p "$OUT"
cd "$HERE"

step() {  # step <name> <command...> : run, print, and keep a log in $OUT/<name>.txt
  local name=$1; shift
  echo "=== $name"
  "$@" 2>&1 | tee "$OUT/$name.txt"
}

# 1. Raw .bin structure: record framing, the 6-beacon map records, timestamps
if [ "$CSV_ONLY" != 1 ]; then
  step 01_parse_bin   python3 parse_bin.py "$BIN"
  step 02_frames      python3 frames.py "$BIN"                    # sensor frame counter -> true frame rate
fi
# 2. Vendor CSVs
step 03_explore     python3 explore.py "$CSV"                     # per-beacon counts / intensity / width
step 04_pose_stats  python3 pose_stats.py "$CSV" "$OUT"           # valid flag, ranges, sigma, jitter, dropouts
step 05_pose_tilt   python3 pose_stats2.py "$CSV"                 # boresight tilt distribution
step 06_model_sel   python3 model_select.py "$CSV/relative_angles.csv" "$OUT"   # which angle->ray convention fits
# 3. Beacon 1668 position from a per-frame pose solved from the 6 mapped beacons (+ leave-one-out validation)
step 07_pnp_1668    python3 analyze_1668.py "$CSV/relative_angles.csv" "$OUT" 4
step 08_report_1668 python3 report_1668.py "$OUT"

if [ "$CSV_ONLY" = 1 ]; then
  echo "CSV_ONLY=1: skipped 01-02 and 09-15 (they need the .bin and the SDK). Step logs in $OUT/"
  exit 0
fi

# 4. Replay the log through the shipped SDK v2.0.1 library (no sensor, no ROS needed)
case "$(uname -m)" in
  x86_64)  PLATFORM=ubuntu ;;
  aarch64) PLATFORM=rpi64 ;;
  *) echo "unsupported architecture $(uname -m)" >&2; exit 1 ;;
esac
mkdir -p "$OUT/replay/out"
echo "=== 09_build_replay ($PLATFORM)"
g++ -O2 -std=c++17 -pthread "$HERE/replay.cpp" \
    -I"$SDK/include" -L"$SDK/bin/$PLATFORM" -lSdsFalcon \
    -Wl,-rpath,"$SDK/bin/$PLATFORM" -o "$OUT/replay/replay"
cp "$BIN" "$OUT/replay/log_copy.bin"
step 10_replay       "$OUT/replay/replay" "$OUT/replay/log_copy.bin" "$OUT/replay/out"
step 11_replay_check python3 replay_check.py "$CSV" "$OUT/replay/out"            # replay == vendor CSVs?
step 12_tri_pose6dof python3 tri_with_pose6dof.py "$OUT/replay/out" "$OUT"       # 1668 using SDK Pose6Dof
step 13_pnp_vs_pose  python3 pnp_vs_pose.py "$OUT/replay/out" "$OUT"             # realistic accuracy
step 14_tilt_rot     python3 check_tilt_rot.py "$OUT/replay/out" "$OUT"          # constant rotation offset
step 15_hightilt     python3 check_hightilt.py "$OUT/replay/out" "$OUT"          # are >84 deg tilts real?

echo "Done. Step logs in $OUT/"
