# falcon_log_analysis

These scripts analyse a Sixdof Kipa recording (`Raw/falcon_log.bin`) and the vendor CSV export (`Raw/raw_csv/`). They produced every number in [the 2026-12-03 fact-check](../../docs/reviews/2026-12-03-fact-check-process-and-review.md), and you can re-run them on any new `.bin` recording, for example one recorded on the drone with `DataPlaybackMode::RECORD`.

## Run

```bash
tools/falcon_log_analysis/run_all.sh                          # Raw/falcon_log.bin + Raw/raw_csv
tools/falcon_log_analysis/run_all.sh my_flight.bin my_csv_dir # another recording
OUT=/tmp/fla tools/falcon_log_analysis/run_all.sh             # put outputs elsewhere
```

- **Inputs are read-only.** The SDK replay works on a copy of the `.bin`.
- **Outputs** go to `out/` (git-ignored, about 100 MB). That includes each step's printed output as `out/NN_<step>.txt`.
- **Run time** is a few minutes. The SDK replay plays back in real time, so a 102 s log takes about 102 s.

## Requirements

- Python 3 with `numpy`, `pandas` and `scipy`.
- `g++` (C++17), to build the replay program against the SDK in `SDK/sixdof_falcon_2026_03_08/.../bin/ubuntu` (x86_64) or `bin/rpi64` (aarch64).
- **No sensor, network or ROS needed.** SDK v2.0.1 replays a recording with an empty `Config`.
- **The CSV-based steps need a CSV export** of the same recording, in the format of the files in `Raw/raw_csv/`. The replay itself writes equivalent CSVs (`out/replay/out/*_cb.csv`). For a new flight log, point the CSV argument at a vendor export, or adapt the scripts to read those replay CSVs.

## What each step checks

| Step | Script | Checks |
|---|---|---|
| 01 | `parse_bin.py` | Record framing of the `.bin` (`"sDs"` + 3-char tag + `uint16` length + `FE FD FC FB 00 00 00 00` trailer), the beacon-map records (tag `756`, fixed-point 1/65536 m), host timestamps, and other config records. |
| 02 | `frames.py` | Sensor frame counter, which gives the true frame rate (380 Hz in the 2026-11-24 log). |
| 03 | `explore.py` | Per-beacon counts, intensity and width; rows per file. |
| 04 | `pose_stats.py` | `valid` flag, position ranges, reported σ (median and 95th percentile, by distance), sample jitter, dropouts and jumps. |
| 05 | `pose_stats2.py` | Sensor boresight tilt relative to the pad normal. |
| 06 | `model_select.py` | Which relative-angle-to-ray convention fits the data. The answer is ray ∝ (tan x_angle, 1, tan z_angle). |
| 07–08 | `analyze_1668.py`, `report_1668.py` | Solve the sensor pose per frame from the 6 mapped beacons, then triangulate the unmapped beacon 1668. Each mapped beacon is left out in turn and re-triangulated, which validates the method. |
| 09–10 | `replay.cpp` | Builds and runs the SDK v2.0.1 replay; writes the pose, relative-angle, field-of-view, heartbeat and message callbacks to CSV. |
| 11 | `replay_check.py` | Checks that the replay reproduces the vendor CSVs. |
| 12 | `tri_with_pose6dof.py` | Triangulates 1668 again using the SDK's own `Pose6Dof`. |
| 13 | `pnp_vs_pose.py` | Compares the independent per-frame pose with `Pose6Dof`, which gives a realistic accuracy estimate. |
| 14–15 | `check_tilt_rot.py`, `check_hightilt.py` | Constant rotation offset between the two pose sources; whether reported tilts above about 84° are real. |

`pnp_common.py` holds shared code: the measured beacon map, the angle and ray models, the per-frame pose solver, and least-squares ray intersection.

## Conventions these scripts rely on

All of these were confirmed from the data.

- **`Pose6Dof`** is the sensor pose in the map frame (T_map←sensor). The quaternion is stored as w, x, y, z.
- **Sensor frame:** +x right, +y out of the lens (the optical axis), +z completes a right-handed frame.
- **Map frame:** the beacons lie in the x–z plane and +y is the pad normal pointing into the pad, so a sensor above the pad has y < 0.

These are exploratory analysis scripts, not production code, and they have no tests.
