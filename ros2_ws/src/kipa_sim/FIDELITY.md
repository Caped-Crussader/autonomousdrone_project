# Fake Kipa sensor: fidelity against the real log

Plan Task 9 Step 4 says the fake sensor may be used only if its output, run through the
same analysis tools as the real recording, matches the real numbers. This file records
that check.

- **Real data:** `Raw/raw_csv/` (the 2026-11-24 indoor log, 102 s, d = 0.67–2.81 m).
- **Fake data:** `fake_kipa_node` with `csv_dir` set, during a SITL flight with
  `fly_pattern.py --pattern fidelity`. That is ~100 s of scripted motion over the pad at
  sensor heights 0.7–3 m, a stand-in for hand-flying in QGC, which a headless session
  cannot do.
- **Analysis:** `CSV_ONLY=1 OUT=<dir> tools/falcon_log_analysis/run_all.sh none <csv_dir>`
  (steps 03–08), identical for both datasets.
- **Date / code:** 2026-12-21, branch `sima`, Task 9 commit; Gazebo Harmonic 8.15, PX4
  v1.17.0 SITL, real-time factor 1.00.

## Verdict: PASS (all four plan criteria)

| Criterion (plan Task 9 Step 4) | Real log | Fake | Result |
|---|---|---|---|
| `06_model_sel` picks `tan` | `tan` 0.707 mrad (azel 7.39, elaz 7.98) | `tan` 0.446 mrad (azel 4.67, elaz 4.56) | ✅ |
| `08_report_1668` triangulates 1668 within 0.02 m of (0.0, −0.015, 0.29) | (0.002, −0.0174, 0.2922) | (0.000, −0.015, 0.290); error < 0.3 mm | ✅ |
| `04_pose_stats` σ medians within ±30 % per distance band | see table | see table | ✅ (largest gap +24 %) |
| Second-difference jitter 0.3–1.0 mm | (0.348, 0.537, 0.652) mm | (0.498, 0.499, 0.496) mm | ✅ |

The 1668 check is the important one: the real-log tools solve the sensor pose from the fake's
relative angles and recover the unmapped beacon where the fake placed it. That shows the angle
convention and the map frame of the fake agree with the real tools (Review Focus #2). The
leave-one-out check recovers each mapped beacon to 0.1–0.2 mm.

### σ versus distance

The statistic was fixed before the flight: the median of the worst-axis reported σ (what the
gate tests), per 0.4 m band of d = |p_MS|, over healthy rows. Healthy rows are more than ~1 s
away from any row with σ > 10 cm. `04_pose_stats` prints this table (added in Task 9).

| d band [m] | real rows | real d_med | **real σ [cm]** | fake rows | fake d_med | **fake σ [cm]** | fake / real |
|---|---|---|---|---|---|---|---|
| 0.2–0.6 | 0 | — | — | 568 | 0.503 | 0.78 | (no real data) |
| 0.6–1.0 | 7930 | 0.920 | **0.78** | 6918 | 0.779 | **0.78** | 0 % |
| 1.0–1.4 | 4398 | 1.076 | **1.03** | 3206 | 1.068 | **1.03** | 0 % |
| 1.4–1.8 | 836 | 1.497 | **1.70** | 4474 | 1.668 | **2.10** | +24 % (fake d_med is 0.17 m larger) |
| 1.8–2.2 | 11934 | 2.028 | **2.92** | 4452 | 2.142 | **3.08** | +5 % |
| 2.2–2.6 | 6960 | 2.281 | **3.34** | 4645 | 2.293 | **3.36** | +1 % |
| 2.6–3.0 | 0 healthy | — | — | 4000 | 2.699 | 3.96 | (extrapolated) |
| 3.0–3.4 | 0 | — | — | 3689 | 3.149 | 4.77 | (extrapolated) |

**Read this with care:** the agreement is close **by construction**. In Task 9 the fake's
σ(d) was changed from the plan's `max(0.007, 0.0125·d)` to a table fitted to exactly these
real medians (`SensorModelConfig::sigma_table_*`, see the sima worklog). Before that change
the fake was +47 % at 0.6–1.0 m and +31 % at 1.0–1.4 m, which fails this criterion. So this
row confirms the export path (model → message → CSV → tool) and the quantization. It does
not independently validate the noise model.

- **Per axis:** the fake is isotropic, so on the real log's smaller axes it is noisier than
  reality. The real axes are x 1.66, y 2.50, z 2.87 cm at 1.8–2.2 m. That errs on the hard
  side.
- **Beyond 2.3 m** the real log has no healthy data. The fake continues the last segment's
  slope (1.63 cm/m), reaching about 7.8 cm at 5 m. That is an assumption until the
  process.md §9 outdoor sweep.

### Other numbers (not gate criteria)

| Quantity | Real log | Fake | Note |
|---|---|---|---|
| Frame rate | 380.0 Hz | 380.1 Hz in sim time; 380.0 Hz wall (`ros2 topic hz`, RTF 1.00) | Task 9 Step 2 |
| `valid` flag | always 1 | always 1 | by design |
| Attitude σ (reported) | median (0.388, 0.388, 0.317)° | 0.388° all axes | `att_bias_deg` 0.4 → 3 steps of 2⁻¹⁶ |
| Attitude "step std" | (0.071, 0.061, 0.054)° | (0.0145, 0.0143, 0.0147)° | Not comparable: the real log was hand-held and rotating; the fake's drone is level. |
| Failure episodes (σ > 10 cm) | 4 in ~94 s of lock (peaks 15, 15, 66, 89 cm) | 1 in ~90 s (peak 61 cm) | The fake fails less often. `degrade_rate_per_s` = 1/60 is the plan value; raise it to stress the gate. |
| Freeze before loss | 97 bit-identical samples | 95 identical rows | |
| Silence after a degrade | 3.03 s | 3.003 s | `relocalize_s` |
| Largest jump | 0.355 m | 0.417 m | The fake's includes ~3 s of drone motion during the gap. |

## How to reproduce

You need the world, PX4 (with the sim params, and `NAV_DLL_ACT 0` set at runtime), the XRCE
agent, and:

```bash
ros2 launch kipa_sim fake_kipa.launch.py csv_dir:=$HOME/fake_csv
ros2 run kipa_sim fly_pattern.py --pattern fidelity --ros-args -p use_sim_time:=true
# after landing, stop the launch (Ctrl-C) and run:
CSV_ONLY=1 OUT=$HOME/fake_an tools/falcon_log_analysis/run_all.sh none $HOME/fake_csv
```

Rerun this check whenever `SensorModelConfig` defaults change, for example after the outdoor
characterisation.
