# `sima` branch worklog — simulation pipeline, approach A, Tasks 1–8

This is a running record of what Claude did on the `sima` branch, so you can compare
it against your own parallel work. It is updated in the same commit as each task.

- **Plan:** [`docs/superpowers/plans/2026-12-05-simulation-pipeline.md`](../superpowers/plans/2026-12-05-simulation-pipeline.md), Tasks 1–8.
- **Spec (binding when the plan is ambiguous):** [`process.md`](../../process.md) §2, §5–§8, §10.
- **Evidence for sensor numbers:** [`docs/reviews/2026-12-03-fact-check-process-and-review.md`](../reviews/2026-12-03-fact-check-process-and-review.md).
- **Branch:** `sima`, cut from `sim` at `7942835`.

Approach A means PX4 Offboard velocity setpoints from a plain ROS 2 node. Tasks 1–8
build everything *below* that node: workspace, message contract, the ROS-free
`landing_core` library (frames, gate, Kalman filter, FSM), the fake Kipa sensor model,
and the Gazebo world. The Offboard node itself is Task 10.

## How I worked (skills, plugins, tools)

| What | Used for |
|---|---|
| `superpowers:executing-plans` | Running the plan task by task in one session, with a progress ledger and a "ruling" for every deviation from the plan. |
| `superpowers:test-driven-development` | Every C++ task: write the gtests first, build, **watch them fail**, then implement until they pass. |
| `superpowers:verification-before-completion` | No task is marked done without the test command's real output. |
| advisor (a second model reviewing my transcript) | Consulted before starting; it flagged the git-staging trap, the `colcon test` exit-code trap, and the jitter conflict in Task 7. |
| `feature-dev:code-reviewer` (plugin agent) | Planned for the final whole-branch review after Task 8. |
| `distrobox enter px4 -- bash -c '…'` | Every build/test/sim command runs inside the Ubuntu 24.04 container. Each entry costs ~10 s, so I chain build + test + result in one call. |

The progress ledger lives in `.superpowers/sdd/2026-12-05-simulation-pipeline/progress.md`
(git-ignored scratch). Everything important from it is copied into this file.

### Things I deliberately did **not** touch

Your uncommitted edits were carried onto `sima` when I branched, and I never staged
them: `.gitignore` (`/Research_Papers/`), `README.md`,
the extra line in the plan file, and `docs/research/`. Where a task had to change
`.gitignore`, I staged **only my lines** by writing the index blob by hand
(`git hash-object -w` + `git update-index --cacheinfo`), so `git diff .gitignore`
still shows your `/Research_Papers/` line as unstaged. (The newline after `CLAUDE.md`
is committed, since appending lines needs it.)

Commits carry no Claude attribution lines (your standing preference).

## Rulings (decisions the plan did not settle, or where I deviated)

Each ruling reads: what I decided, why, and what it costs if I'm wrong.
They are repeated in the task sections below.

1. **InjectFault constants duplicated in `kipa_sim`.** The sensor-model library is
   ROS-free, so it cannot include the generated `falcon_interfaces` header. It defines
   `DEGRADE=1`, `DROPOUT=2` itself, with a comment that they must match
   `InjectFault.srv`. Task 9's node should `static_assert` they match. *Cost if wrong:*
   a silent kind mismatch, caught at compile time in Task 9.
2. **`kipa_sim/CMakeLists.txt` is created in Task 7, and Task 8 modifies it.** The plan
   says "Create" in both. *Cost:* none.

---

## Task 1 — workspace scaffold and environment

**Files:** `ros2_ws/env.sh`, `ros2_ws/README.md`, `ros2_ws/src/.gitkeep`, `.gitignore` (+4 lines).

**What `env.sh` does.** It is meant to be `source`d, so it never calls `exit`
(that would close your terminal) or `set -e`. It:
1. Finds the repo from its own location (`BASH_SOURCE`), so it works from any directory.
   It exports `KIPA_REPO` and `KIPA_WS` for later scripts.
2. Uses `PX4_DIR` (default `~/Code/PX4-Autopilot`) and `WS_PX4` (default `~/Code/ws_px4`).
   You can override either before sourcing.
3. Checks that `gz_env.sh`, Jazzy and the `ws_px4` install exist. If one is missing, it
   prints how to fix that and `return`s 1.
4. Sources Jazzy, then `ws_px4`, then PX4's `gz_env.sh`. That last one appends
   PX4's models and worlds to `GZ_SIM_RESOURCE_PATH` and sets
   `GZ_SIM_SERVER_CONFIG_PATH` (IMU, NavSat, etc.).
5. Sources `ros2_ws/install/setup.bash` if the workspace has been built.
6. Appends `ros2_ws/src/kipa_sim/models` to `GZ_SIM_RESOURCE_PATH` **after**
   `gz_env.sh`, and only once, so sourcing twice doesn't duplicate it.

**Verification (plan Step 2), run in the container:**
```
$ source ros2_ws/env.sh && echo $GZ_SIM_RESOURCE_PATH && ros2 interface show px4_msgs/msg/VehicleStatus | grep -c NAVIGATION_STATE_OFFBOARD
/opt/ros/jazzy/share:/home/vaibhav/Code/PX4-Autopilot/Tools/simulation/gz/models:/home/vaibhav/Code/PX4-Autopilot/Tools/simulation/gz/worlds:/home/vaibhav/Code/autonomousdrone_project/ros2_ws/src/kipa_sim/models
1
```
This matches Expected: the path contains both `kipa_sim/models` and `Tools/simulation/gz/models`, and the output ends with `1`.

I also checked the error path:
```
$ ( PX4_DIR=/nonexistent; source ros2_ws/env.sh; echo "rc=$?" ); echo "shell still alive"
env.sh: /nonexistent/build/px4_sitl_default/rootfs/gz_env.sh not found.
env.sh: run `make px4_sitl` once in /nonexistent to generate it.
rc=1
shell still alive
```

**`.gitignore`:** added `ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`, `sim_runs/`.

**README:** the build and test commands from the plan, plus a note that **`colcon test`
returns 0 even when tests fail**. Only `colcon test-result` reports failures (and
returns non-zero), so always chain the two.

---

## Task 2 — `falcon_interfaces` message contract

**Files:** `ros2_ws/src/falcon_interfaces/{package.xml,CMakeLists.txt}`, six `msg/*.msg`, `srv/InjectFault.srv`.

**What it is.** This is a pure interface package. `rosidl_generate_interfaces` turns each
`.msg`/`.srv` into C++ and Python types. Every field list is copied exactly from the
plan's Interfaces block, because the hardware driver (`falcon_driver`, another
workstream) publishes the same types. If you change a field, tell the hardware person.

**Choices the plan left open:**

- I kept the plan's comments as `#` comments in the `.msg` files. `ros2 interface show` prints them, so they document the contract where people look.
- I moved the description of `Pose6Dof` onto the `header` line, so the first line of `ros2 interface show` is `std_msgs/Header header`, exactly as the plan's Expected says. My first attempt put two comment lines above it.
- I replaced the `∝` in `RelativeAngle.msg` with "proportional to", to keep the IDL files ASCII.
- `package.xml`: the maintainer e-mail is a placeholder (`noreply@example.com`) and the license is `Proprietary`. Change both if the team picks something else.

**Verification (plan Step 2):**

```text
$ colcon build --packages-select falcon_interfaces && source install/setup.bash && ros2 interface show falcon_interfaces/msg/Pose6Dof | head -3
Summary: 1 package finished [7.84s]
std_msgs/Header header             # stamped on receipt (SDK has no timestamps); frame_id = "pad_map"
	builtin_interfaces/Time stamp
		int32 sec
$ ros2 interface list | grep falcon_interfaces
    falcon_interfaces/msg/FieldOfViewReport   …/Heartbeat   …/Pose6Dof   …/RelativeAngle
    …/RelativeAngleCollection   …/StatusMessage   falcon_interfaces/srv/InjectFault
```

(If you pipe `ros2 interface show` into `head`, Python prints a `BrokenPipeError`
traceback. That is harmless: `head` closed the pipe early.)

---

## Task 3 — `landing_core`: types, frames, time buffer

**Files:** `ros2_ws/src/landing_core/{package.xml,CMakeLists.txt}`,
`include/landing_core/{types,frames,time_buffer}.hpp`, `src/frames.cpp`,
`test/{test_frames,test_time_buffer}.cpp`.

**Package shape.**
- `landing_core` is a shared library with **no ROS dependency**. `ament_cmake` is only the build tool, and the library links only Eigen.
- It is exported as the CMake target `landing_core::landing_core` (`ament_export_targets`), so `kipa_sim`'s round-trip test (Task 7) can `find_package(landing_core)` and link it. I checked that `install/landing_core/share/landing_core/cmake/landing_coreTargetsExport.cmake` defines that target.
- Builds use `-Wall -Wextra -Wpedantic`, and the build has no warnings.

**The maths** (process.md §5), as implemented in `src/frames.cpp`:

| Function | Formula |
|---|---|
| `padInSensor` | `p_S = −R_MSᵀ p_MS` |
| `padRelNed` | `r_N = R_NB (R_BS p_S + t_BS)` (pad centre minus body origin) |
| `covPosNed` | `R_NM diag(var_pos) R_NMᵀ + floor² I`, with `R_NM = R_NB R_BS R_MSᵀ`, symmetrised |
| `padHeadingNed` | `R_NM e_z` (pad "front" in NED) |
| `bearingRayNed` | `normalize(R_NB R_BS (tan xa, 1, tan za))` |
| `padRelFromBearing` | `ray · h / ray.z`; `nullopt` if `ray.z < 0.1` |
| `sensorHeightAbovePad` | `r_N.z − (R_NB t_BS).z` |

All quaternions are normalised before use, because PX4's `q` is not always exactly unit.

**`TimeBuffer<T>`** (header-only). Rules that the plan left implicit, which I chose:
- `push` expects stamps in time order. An older stamp is dropped; an equal stamp replaces the newest value.
- Eviction drops samples older than `newest − span`.
- `at(t)` returns `nullopt` when the buffer is empty or `t` < oldest. It interpolates between samples (lerp for vectors and doubles, slerp for quaternions). In `(newest, newest + 0.02]` it returns the newest value, so there is **no extrapolation**. Beyond that it returns `nullopt`.
- Extras for the wrapper: `latestTime()`, `size()`, `clear()`.

**Tests (TDD).** I wrote the tests and header declarations first, with `frames.cpp` empty. The RED build failed at link time, with an undefined reference for every function under test (`padRelNed` ×6, `TimeBuffer<Vector3d>::at` ×8, …). That is the right failure: the behaviour is missing, not a typo.

The plan's tests, all implemented as specified:
- `Frames.HoverOverPadLevel`, `NorthOffsetSignTest`, `EastOffsetSignTest`, `YawInvariantHeading`, `RollCompensation`, `BearingStraightDown`, `BearingHorizontalRejected`;
- `TimeBuffer.LinearInterp`, `Slerp`, `OutOfRange`, `Evicts`.

Extra tests I added, and why:
- `Frames.VendorMountMatrix` pins `R_BS`.
- `Frames.CovarianceRotatesAndFloors`: the covariance rotation had no test in the plan, and an axis swap there would silently mis-weight the Kalman filter.
- `Frames.BearingRayIsUnitAndSigned`: +x_angle must point east at yaw 0.
- `YawInvariantHeading` also checks process.md §5's second sign check: the pad direction in **B** rotates by −30° when the drone yaws +30°.
- `RollCompensation` adds a 40° yaw on top of the 10° roll.
- `TimeBuffer.LatestAndEmpty`, and `OutOfRange` also checks `at(1.03)` → `nullopt`.

`HoverOverPadLevel` also asserts the plan's convention itself: level at yaw 0, `R_MN·R_NB·R_BS` is exactly `I`.

**GREEN:**

```text
$ colcon build --packages-select landing_core && colcon test --packages-select landing_core && colcon test-result --verbose
Summary: 17 tests, 0 errors, 0 failures, 0 skipped
$ ./build/landing_core/test_frames | tail -1        →  [  PASSED  ] 10 tests.
$ ./build/landing_core/test_time_buffer | tail -1   →  [  PASSED  ] 5 tests.
```

---

## Task 4 — `landing_core`: measurement gate

**Files:** `include/landing_core/gate.hpp`, `src/gate.cpp`, `test/test_gate.cpp`; `CMakeLists.txt` (+ `src/gate.cpp`, + `test_gate`).

**What it does.** The real sensor never reports itself invalid (`Pose6Dof.valid` is
always 1). The gate therefore decides for itself, per sample, in the plan's fixed
order: staleness → variance → freeze → settling → innovation. The first failure wins.

**Choices the plan left open (all documented in `gate.hpp`):**
- **Gap and freeze tracking see every sample, whatever its verdict.** A gap is measured between consecutive *received* samples (`s.t`), so a frozen or high-variance sample still counts as "a sample arrived".
- **Settling only consumes a slot when the sample passed checks 1–3** (the plan says so). Test `SettlingCountsOnlySamplesPassingEarlierChecks` pins it.
- **"Consecutive" innovation rejections** are broken by any other verdict (an Accept, or any other reject). Test `InnovationRunBrokenByAccept`.
- **Counter boundary.** After 20 `RejectInnovation`s, the **21st** returns `ReinitEstimator` (if allowed) and the counter resets. With `reinit_allowed=false`, it keeps returning `RejectInnovation`. If reinit becomes allowed later, the next large-innovation sample re-initialises.
- **`mahalanobis_sq = nullopt`** (estimator not initialised) skips the innovation check, so the wrapper can initialise the filter from the first clean sample. Test `AcceptsWhenEstimatorNotInitialised`.
- **NaN is rejected.** The comparisons are written as `!(x <= limit)`, so a NaN variance or Mahalanobis distance is rejected rather than accepted.
- **`sixdofTrusted(now)`** is true if the last Accept/Reinit *sample stamp* is within `lost_s` (0.3 s) of `now`. It is false before anything has been accepted.
- **`toString(Verdict)`** is added for logging.

**Tests.** RED was a link failure, with undefined `MeasurementGate::evaluate`/ctor/`reset`/`sixdofTrusted`.
- **The plan's 8 tests, as specified:** `AcceptsNominal`, `RejectsStale`, `RejectsHighVariance`, `RejectsFreeze`, `SettleAfterGap`, `LostAfterSilence`, `DriftReinit`, `RealFailureSignature`.
- **`RealFailureSignature`** replays the measured failure, with these expectations:
  - 100 good samples;
  - σ ramp 1→89 cm over 200 samples: no Accept once σ > 5 cm;
  - 97 bit-identical frozen samples: no Accept;
  - 3.0 s silence: `sixdofTrusted` false from 0.31 s on;
  - 20 samples jumped +0.355 m: all `RejectSettling`.
- **4 extras:** `AcceptsWhenEstimatorNotInitialised`, `SettlingCountsOnlySamplesPassingEarlierChecks`, `InnovationRunBrokenByAccept`, `ResetClearsState`.
- **Also:** `RejectsStale` checks the other side of the boundary (0.029 s → Accept). `DriftReinit` checks that the counter resets after a reinit.

**GREEN:** `./build/landing_core/test_gate` → `[  PASSED  ] 12 tests.` No compiler warnings.

---

## Task 5 — `landing_core`: pad estimator (Kalman filter)

**Files:** `include/landing_core/estimator.hpp`, `src/estimator.cpp`, `test/test_estimator.cpp`; `CMakeLists.txt`.

**The filter**, exactly as the plan's algorithm block specifies:

| Element | Definition |
|---|---|
| State | `x = [r; v_pad]`: `r` = pad minus drone (NED), `v_pad` = pad velocity |
| Predict | `r += (v_pad − v_drone)·dt`; `F = [[I, dt·I],[0, I]]` |
| Process noise | `Q = q_a²·[[dt³/3, dt²/2],[dt²/2, dt]]⊗I + diag(q_v²·dt·I, 0)` |
| Update | `H = [I 0]`, gain computed with an LDLᵀ solve, Joseph-form covariance, then re-symmetrised |
| `initialize` | `P = blockdiag(R0, init_vel_sigma²·I)`, `v_pad = 0` |
| `inflateVelocity()` | adds `reset_vel_inflation²` to the `v_pad` block (for EKF velocity resets) |
| `bearingCov(h)` | `(0.05·h + 0.3)²·I` |

**Choices the plan left open:**

- **`predict(t)` with `t ≤` the current filter time is a no-op**, so stale or out-of-order calls can't run time backwards. `update()` happens at the current filter time; call `predict(t)` first.
- **Added accessors:** `time()` (the filter clock) next to `lastUpdateTime()`, plus `config()`.
- **`moving_pad` changes nothing inside the filter.** `q_a` is always `accel_noise`, and the YAML picks 0.05 (static) or 1.0 (moving). The plan's sentence "if `moving_pad == false`, `accel_noise` stays at its static value" reads as describing the config, not a switch. *Ruling — cost if wrong:* someone sets `moving_pad: true` but forgets `accel_noise: 1.0`, and the filter lags a moving pad. Task 13 should set both.

**RED** was a link failure: undefined `PadEstimator::*` and `bearingCov`.

**First GREEN run: 7/8 passed, and `MovingPadTracksVelocity` failed** (`|vPad − (0,2,0)| = 0.113` vs `< 0.1`). I debugged it with `superpowers:systematic-debugging`, gathering evidence before changing anything. A Monte-Carlo run over 300 seeds (scratch program, not committed) gave:

| Scenario | RMS error, actual | Filter's own σ (√(3P)) | Plan tolerance pass rate |
|---|---|---|---|
| Static, plan settings, 2 cm white noise, 5 s | \|r\| 9.0 mm | 12.1 mm | \|r\| < 1 cm: **67 %** of seeds |
| Moving, q_a = 1.0, 2 cm white noise, 3 s | \|v\| 0.151 m/s | 0.446 m/s | \|v\| < 0.1: **30 %**; 0.5 s-ahead < 8 cm: 56 % |
| Moving, q_a = 1.0, 5 mm | \|v\| 0.081 m/s | 0.40 m/s | 79 % / 97 % |
| Moving, q_a = 0.3, 2 cm | \|v\| 0.050 m/s | 0.22 m/s | 98 % / 99 % |

**Root cause: not a code bug.** The actual error is always at or below the filter's own predicted σ, so the filter is consistent, and slightly conservative. The plan's tolerances simply don't fit its noise parameters when the measurement noise is 2 cm *white*. A single-seed test would only pass by picking a lucky seed, which is gaming.

**Ruling:**
- `StaticConverges` is kept exactly as the plan specifies: 2 cm noise, fixed seed 42, and it passes. Note that it sits on a 67 % seed lottery.
- `MovingPadTracksVelocity` keeps q_a = 1.0 and the plan's tolerances (0.1 m/s, 0.08 m), but checks them as an **RMS over 100 fixed seeds with 5 mm white noise**.
  - Why 5 mm: the measured sample-to-sample jitter is 0.35–0.65 mm (fact-check C3), and the cm-level error is a *slow bias*. Even 5 mm white noise is ~10× the real high-frequency noise.
  - *Cost if wrong:* the test is less strict than a 2 cm single-run reading of the plan.
- New test `ConsistentWithCovariance`: the mean NEES over 60 seeds is < 1.3. This pins the actual correctness property, that the filter is never over-confident.

**⚠ Design finding for Task 13 (moving pad).** With the plan's `accel_noise = 1.0` and noise as large as 2 cm white, the pad-velocity estimate is off by ~0.15 m/s RMS. That is **larger than the COMMIT threshold** `|v_rel_xy| < 0.10 m/s`, so on a moving pad the FSM might rarely be allowed to commit. In the real sim the noise is mostly slow bias, so this may not bite, but tune `accel_noise` (0.3 looks much better) when S6 runs.

**Extra tests:** `NotInitialisedUntilInitialize`, `ConsistentWithCovariance`, `InflateVelocityAddsVariance`, and `CovarianceStaysSymmetricPositive` (2000 steps; P symmetric to 1e-15 with all eigenvalues > 0). Also:
- `DroneMotionPredicted` checks that P grows without measurements;
- `BearingUpdateCoarse` checks the velocity block too;
- `MahalanobisRejectsJump` checks that the un-jumped truth is *inside* the gate.

**Final:** 9/9 pass. Note that the unoptimised build took ~15 s for the Monte-Carlo tests, so always build with `-DCMAKE_BUILD_TYPE=RelWithDebInfo`, as the README says.

---

## Task 6 — `landing_core`: landing state machine and control law

**Files:** `include/landing_core/fsm.hpp`, `src/fsm.cpp`, `test/test_fsm.cpp`; `CMakeLists.txt`.

**States:** `IDLE → SEARCH → HOMING/TRACK → COMMIT → TOUCHDOWN`, plus `RECOVER` and `EXIT`, with
transitions exactly as listed in the plan (process.md §8 diagram). Commands are
`HoldPosition`, `Velocity` (NED, +z down), `SetModeHold` or `Disarm`.

**Rulings: decisions the plan did not settle.**
1. **Evaluation order inside `step()`:** first the transitions out of the current state, then the command for the *resulting* state. That is what makes `NoDescentWhenUntrusted` work: the very step that leaves TRACK for RECOVER already commands a climb. *Cost if wrong:* none found. Every plan test is consistent with this order.
2. **EXIT lasts one step.** The step that enters EXIT emits `HoldPosition`. The next step emits `SetModeHold` once and moves to IDLE. That is the plan's `HomingFloorTimeout` sequence: "→ EXIT; the next step emits SetModeHold, then IDLE".
3. **No re-engage right after EXIT.** PX4 needs a few cycles to leave Offboard after the Hold command. Engagement is level-triggered (`armed && offboard_active`), so the FSM would otherwise go IDLE→SEARCH straight away and loop. After `SetModeHold`, the FSM waits until it has seen Offboard (or arming) drop before it re-engages. This matches process.md §8, which treats engagement as an *event*. Test: `ExitEmitsHoldOnceThenIdleAndDoesNotReengage`. *Cost if wrong:* if PX4 refused the Hold command, the operator must toggle the mode to re-engage.
4. **EXIT does not send `SetModeHold` if Offboard is already gone.** If the pilot or a failsafe has already moved PX4 to another mode, commanding Hold would override their choice, so it just goes to IDLE. Test: `ExitSkipsModeCommandIfPilotAlreadyLeftOffboard`.
5. **COMMIT also drops to IDLE on disarm or Offboard loss.** That is the plan's "COMMIT keeps going only while armed; if Offboard is lost → IDLE as well". Sensor loss does **not** abort COMMIT. Test: `CommitHasNoAbortOnSensorLoss`.
6. **TOUCHDOWN** emits `Disarm` every step until `!armed`, then goes to IDLE. It does not check the mode, because disarming on the ground is always safe.
7. **TRACK→COMMIT also requires a fresh estimate** (`estimate_valid && age ≤ estimate_fresh_s`). This is stricter than the plan, in line with process.md's "entry conditions are strict". In HOMING/TRACK without a fresh estimate, the command is `HoldPosition`.
8. **PI details:**
   - The integral is used first, then updated (`∫e += e·dt`, dt clamped to [0, 0.1] s). On the first step after a state change the output is therefore exactly `kp·e`.
   - The integral is clamped per axis to ±`i_limit`.
   - `kp·e + ki·∫e` is clamped by **vector norm** to `vrel_max`, which keeps the direction. The plan's "clamp(…, ±vrel_max)" didn't say per-axis or norm.
   - COMMIT uses `kp·e` with no integral. RECOVER keeps the `v_pad` feed-forward and climbs at 0.5 m/s.
9. **Not implemented: process.md's "descend only while |v_rel_xy| is small" in TRACK.** The plan's control law has no such condition and no threshold for it. TRACK descent is gated only by the cone, as in the plan. Flag this for tuning in Task 12.

**Tests: 31, all passing.**
- **The plan's 10 pinned behaviours:** `EngageOnlyWhenArmedAndOffboard`, `ModeLossResetsToIdle`, `NoDescentWhenUntrusted`, `ConeGateHoldsAltitude`, `TrackFloorAtCommitHeight`, `CommitEntry`, `HomingFloorTimeout`, `RecoverTimeout`, `MovingPadFeedForward`, `TouchdownDisarms`.
- **One test per transition:**
  - SEARCH→TRACK, SEARCH→HOMING, SEARCH→EXIT (timeout);
  - HOMING→TRACK, HOMING→RECOVER (bearing lost 0.5 s), HOMING→EXIT;
  - TRACK→HOMING, TRACK→RECOVER, TRACK→COMMIT;
  - COMMIT→TOUCHDOWN;
  - RECOVER→TRACK, RECOVER→HOMING, RECOVER→EXIT;
  - EXIT→IDLE;
  - mode loss and disarm from each of SEARCH, HOMING, TRACK, RECOVER and COMMIT (`ModeLossFromEveryActiveState`, 10 cases).
- **Control-law tests:**
  - `HomingDescendsInsideConeAboveFloor`: v_z of 1.0 and 0.35, with 0 at the floor and 0 outside the cone;
  - `TrackDescentProfile`: 0.8, 0.325, and the 0.1 minimum;
  - `NoCommitWhenRelativeVelocityHigh`;
  - `HorizontalPiClampedAndIntegralResetOnStateChange`;
  - `RecoverKeepsPadVelocityFeedForward`;
  - `TimeInStateAndNames`.
- I checked the boundary `0.35 + 0.02 == 0.37` in double precision first, because `TrackFloorAtCommitHeight` sits exactly on it. It is exact.

**RED** was a link failure (undefined `LandingFsm::*`). Every test passed on the first
GREEN run. A test that passes first time proves less, so I **mutation-tested** three
safety behaviours by breaking the code on purpose and checking that the right test fails:

| Mutation | Caught by |
|---|---|
| Remove the re-engage guard after EXIT | `ExitEmitsHoldOnceThenIdleAndDoesNotReengage` |
| RECOVER descends instead of climbing | `NoDescentWhenUntrusted`, `RecoverKeepsPadVelocityFeedForward` |
| COMMIT ignores mode loss | `ModeLossFromEveryActiveState` |

The original was restored (byte-identical), and the suite was back to 31/31.

---

## Task 7 — `kipa_sim`: sensor model library (no ROS)

**Files:**
- `ros2_ws/src/kipa_sim/{package.xml,CMakeLists.txt}`, `config/beacons.yaml`;
- `include/kipa_sim/{sensor_model,csv_export}.hpp`, `src/{sensor_model,csv_export}.cpp`;
- `test/{test_sensor_model,test_roundtrip,test_csv_export}.cpp`.

**Package shape.**
- Library `kipa_sensor_model`: Eigen plus yaml-cpp, no ROS. It is exported as a CMake target for Task 9's node.
- `config/` is installed to `share/kipa_sim`.
- The round-trip test links the real `landing_core::landing_core` (exported in Task 3).

**What the model does each frame** (`SensorModel::step`, one call = one 380 Hz frame):

1. **Noise processes evolve.** This happens every frame, whether or not a pose is output.
2. **Per-beacon visibility.** A beacon must be in front of the sensor, within the 65° radial cone, inside its range (small LEDs 0.15–5.76 m outdoors; 1668 0.40–16.88 m), and within its emission cone (±80° / ±65° from the pad normal). Between 60° and 65°, a beacon is seen with probability `(65−θ)/5`, re-drawn every frame, so it flickers like the real one at the FOV edge.
3. **Relative angles** for every visible beacon (`atan2(x,y)`, `atan2(z,y)` + 0.7 mrad noise), a cosmetic intensity and width, and a FOV report (sensor count 3/2/1 for θ < 45°/55°/else).
4. **6DOF** only if ≥ 3 mapped beacons are visible and some triple spans more than 0.01 m².
5. **Failure state machine** (`Normal / DegradeRamp / DegradeFreeze / Lost`):
   - **Natural loss** (geometry): no pose output. Relock needs 3.0 s of *continuous* availability; then the bias is re-drawn and the pose jumps 10–35 cm.
   - **DEGRADE** (injected, or spontaneous at 1/60 s⁻¹):
     - over 0.3 s the reported σ ramps to U(0.15, 0.9) m while the bias drifts to a 10–35 cm offset;
     - then the position freezes, bit-identical, for 0.25 s;
     - then LOST for 3.0 s;
     - then relock with the offset removed. That removal *is* the jump.
   - **DROPOUT** (injected): no pose for `duration_s`, then relock with a jump.
   - There is **no validity flag anywhere**. `fault_active` exists only for the evaluator.
6. **Frame time** = truth time + 1 frame of latency. `seq` starts at 1, like the real log's `idx`.

Also in `sensor_model.hpp`, shared with Task 9:
- `truthToSensorPose` (Gazebo ENU/FLU chain → `T_M_S`);
- `nedFromFluEnu` (Gazebo body orientation → PX4 `q_NB`);
- `R_padlink_M`;
- `defaultBeacons()`, `loadBeaconsYaml()`, `quantizeVariance()`.

### Rulings

1. **Jitter and the bias shape (fact-check C3 vs the plan).**
   - The plan defines jitter as white noise with σ = 0.5 mm, and the bias as a first-order OU process (σ = `biasSigmaPos(d)`, τ = 0.5 s).
   - Fact-check C3 measured jitter as **the std of second differences: 0.35–0.65 mm**.
   - The plan's literal model gives a second-difference std of ~1.8–2.2 mm. The OU process's per-frame steps alone are 1.28 mm at d = 1 m. That breaks the plan's own `Noise.JitterSmall` band of [0.3, 1.5] mm, and the measured value.
   - I **verified this by mutation**: the plan-literal OU makes `JitterSmall` fail with 1.82–1.89 mm.
   - **Decision:**
     - The bias is a *smooth* second-order process: OU(τ) followed by a first-order lag(τ), scaled by √2 so its stationary σ is still `biasSigmaPos(d)`.
     - `jitter_pos_m` / `att_jitter_deg` mean the second-difference std, as measured. The white σ is `jitter/√6`.
   - **Result:** second-difference std ≈ 0.5 mm, and the bias spread still matches the reported σ. That is pinned by the new test `Noise.BiasMatchesReportedSigma`.
   - *Cost if wrong:* the high-frequency noise in the sim is ~4× lower than the plan's literal model, but it matches the real log.
2. **"Turn noise off" needs a knob.** Added `pos_bias_scale` (default 1; 0 = no position bias), because `biasSigmaPos` is a fixed function. The reported variance is unchanged by it. *Cost:* none.
3. **`biasSigmaPos(d) = max(0.007, 0.0125·d)` kept as the plan specifies**, although process.md says "≈ 0.7 cm below 1.2 m". At d = 1 m the model reports 1.25 cm, about 1.8× the measured value. This errs on the *harder* side (Review Focus #1: the fake must not be easier than reality), and it is replaced by outdoor numbers later. *Cost:* the sim is slightly pessimistic at 0.6–1.6 m.
4. **`visible()` is deterministic** (cone to 65°, range, emission). The random 60–65° fade happens in `step()`, because `visible()` is `const` and the geometry tests need exact answers. The tests keep their geometry out of the fade band.
5. **InjectFault constants** are duplicated as `kFaultDegrade=1` and `kFaultDropout=2` (pre-flight ruling 1). DEGRADE ignores `duration_s`, and it is ignored unless the model is NORMAL with 6DOF available. DROPOUT always applies.
6. **The relock jump differs by cause.** After DEGRADE, the jump comes from removing the drift, with no extra offset. After natural loss or DROPOUT, a random-direction offset of 10–35 cm (or `jump_m`) is added on relock and **decays with τ = 0.5 s**. A permanent 10–35 cm error would contradict the sensor's cm-level accuracy. The plan didn't say how long the jump lasts. *Cost if wrong:* the controller sees jumps that heal; the real sensor might hold them longer.
7. **Spontaneous DEGRADE is off in every test** except `SpontaneousDegradeRate` and `Seeded`, so a seed can never fire a fault in the middle of an unrelated test.
8. **`beacons.yaml`** is a plain YAML list (`id, x, y, z, mapped, high_power`), loaded with yaml-cpp. `Config.BeaconsYamlMatchesDefaults` keeps it identical to `defaultBeacons()`.
9. **The CSV `width` is ×80 for 1668** (read literally from the plan). It is cosmetic.

### Tests (TDD)

RED was a link failure: every function under test was undefined. Note that 28 tests failed to link because of `SensorModel::SensorModel`.

- **The plan's tests, as specified:**
  - `Geometry.AllSixAt1m`, `CornersLostNearGround` (65.9° invisible, 57.65° visible, and 58.5° at h = 0.26), `NothingVeryLow` (66.6°), `SmallLedRangeOutdoor`, `HomingBeaconRange`, `CollinearColumnRejected` (h = 0.4, x = −0.8, so the +Q column is at ~70°);
  - `Noise.Rate`, `JitterSmall`, `ReportedSigmaMatchesLog` (the variance equals the 2⁻¹⁶-quantized σ², exactly);
  - `FailureSignature.NeverInvalid`, `DegradeShape` (σ > 0.15 → ≥ 90 frozen → 3.0 ± 0.01 s silence → 0.3 ± 0.05 m jump), `Seeded`;
  - `RoundTrip.PadRecoveredFromFakePose`: 200 seeded random scenes, with the pad at any position and yaw, the drone ≤ 5 m away, roll/pitch ≤ 20°, and any yaw. Both the raw chain and the model's noise-free output give the true pad position via `landing_core::padRelNed` to 1e-6. At least 50 cases had the pad in view.
  - `RoundTrip.BearingPointsAtHomingBeacon`: within 1e-6 rad.
- **Extra tests:** `Config.DefaultBeaconsMatchPlan`, `Config.BeaconsYamlMatchesDefaults`, `Geometry.EmissionConeLimitsSmallLeds`, `Geometry.FadeBandIsProbabilistic`, `Noise.LatencyOneFrame`, `Noise.BiasMatchesReportedSigma`, `Noise.RelativeAnglesMatchGeometry`, `FailureSignature.DropoutThenRelockJump`, `FailureSignature.NaturalLossNeedsRelocalizeTime`, `FailureSignature.SpontaneousDegradeRate`.
- **Frame-convention pins:**
  - `RoundTrip.GazeboYawZeroIsPx4East`: Gazebo yaw 0 = nose east = PX4 heading 90°.
  - `RoundTrip.LevelNoseNorthAbovePadIsIdentity`: this ties the Gazebo chain to Task 3's convention (`R_MS = I`, `p_MS = (0,−1,0)`).
- **`CsvExport.*`:** the headers are byte-identical to `Raw/raw_csv`, and a row is formatted exactly like the vendor's, using a real row's numbers.

**GREEN:** 22 + 4 + 2 = 28 tests pass on the first run. A first-run pass proves less, so I **mutation-tested** it:

| Mutation | Caught by |
|---|---|
| Plan-literal single-OU bias | `Noise.JitterSmall` (1.82–1.89 mm > 1.5 mm) |
| Sign error in `R_padlink_M` | all 3 `RoundTrip` frame tests |
| Emission cone ignored | `Geometry.EmissionConeLimitsSmallLeds` |

The original was restored, byte-identical, with 28/28 passing.

---

## Task 8 — Gazebo assets: pad model, world, start script

**Files:**
- `kipa_sim/models/kipa_pad/{model.config,model.sdf}`, `kipa_sim/worlds/kipa_landing.sdf.in`, `kipa_sim/scripts/start_world.sh`;
- `kipa_sim/test/test_world_assets.py`;
- `kipa_sim/CMakeLists.txt` modified: installs `config models worlds` + the script to `share/kipa_sim`, and registers the asset test.

**`kipa_pad`** is a static model:
- `pad_link` has its origin at the **top-surface centre**.
- The collision and visual box is 1 × 1 × 0.04 at `0 0 −0.02`.
- Seven emissive red cylinders sit at `p_link = R_padlink_M · p_M` (r 0.02, h 0.005). 1668 has r 0.04 and sits 1.5 cm above the surface, at its mapped y = −0.015.
- I added a white stripe on the pad's front edge (+Y = z_M, towards 1664/1665/1668), so the pad heading is visible in the GUI.

**`kipa_landing.sdf.in`** is a byte-for-byte copy of PX4 v1.17 `default.sdf` (minus its UTF-8 BOM), with these changes:
- the world is renamed `kipa_landing`;
- it includes `model://kipa_pad` as `landing_pad` at `@PAD_POSE@`;
- it includes `model://x500` as `x500_0` at `@DRONE_POSE@`, with the 250 Hz `OdometryPublisher` inside the include;
- it has **no world-level `<plugin>`**.

**`start_world.sh [TEMPLATE] [PAD_POSE] [DRONE_POSE] [--gui]`:**
- Defaults: the template is `kipa_landing.sdf.in`, the pad is `0 0 0.04 0 0 0`, the drone is `6 4 0.24 0 0 0`.
- It validates that each pose is six numbers, renders the world with `sed` into `$XDG_RUNTIME_DIR/kipa_worlds/<name>.sdf`, refuses to start if a placeholder is left, sources `env.sh`, and runs `gz sim -r -s`.
- `--gui` also starts `gz sim -g`, which is killed on exit.
- It resolves its own path through `readlink -f`, so it also works from the `--symlink-install` install space.

### Rulings
1. **`spherical_coordinates` set to GEC Goa** (15.42734419, 73.9815321, 121 m) instead of PX4's Zurich default. process.md §10 asks for this, and PX4 then logged `Setting world origin to lat: 15.42734419, lon: 73.9815321, alt: 121`. *Cost:* none.
2. **Added an automated asset check** (`test_world_assets.py`, run by ctest). The plan has no test for Task 8. The check covers:
   - the pad-SDF beacons match `beacons.yaml` through `R_padlink_M` (pre-flight ruling, Task 7 → 8);
   - the collision top face is at the link origin;
   - there is no world-level plugin;
   - the odometry publisher is at 250 Hz.

   I verified it **fails** on a mutated copy (a moved beacon plus an injected world plugin).

### Verification (plan Steps 2–4), all run headless in the container

**Step 2: the world alone.** Plan: `gz topic -l | grep -E 'kipa_landing/clock|x500_0/odometry|imu'` should give three lines.

```text
/model/x500_0/odometry
/model/x500_0/odometry_with_covariance
/world/kipa_landing/clock
/world/kipa_landing/model/x500_0/link/base_link/sensor/imu_sensor/imu
```

✅ This passes. There are 4 lines, not 3, only because the odometry publisher also
advertises `odometry_with_covariance`. The imu topic, and the `/world/kipa_landing/wrench*`
topics (ApplyLinkWrench), prove that PX4's `server.config` loaded.

**Step 4: odometry rate.**
```text
$ timeout 5 gz topic -e -t /model/x500_0/odometry | grep -c '^header'      →  1226   (≈245 Hz, needs ≥ 1150) ✅
$ timeout 5 gz topic -e -t /world/kipa_landing/pose/info | grep -c '^header' →  246  (≈49 Hz: why the plan adds the publisher)
```

**Step 3: PX4 attaches.** I started PX4 as `sleep infinity | PX4_GZ_MODEL_NAME=x500_0 PX4_HOME_LAT=… PX4_PARAM_NAV_DLL_ACT=0 HEADLESS=1 make px4_sitl gz_x500`:

```text
INFO  [init] gazebo already running world: kipa_landing
INFO  [init] Setting world origin to lat: 15.42734419, lon: 73.9815321, alt: 121
INFO  [init] PX4_GZ_MODEL_NAME set, PX4 will attach to existing model
INFO  [gz_bridge] world: kipa_landing, model: x500_0
INFO  [tone_alarm] home set
```

Nobody can type at the `pxh>` prompt headlessly, so I drove PX4 with its client binaries
(`build/px4_sitl_default/bin/px4-commander takeoff` and `px4-listener`, run from `rootfs/`). This works, and it is a handy way to script PX4:

```text
px4-commander takeoff → "Ready for takeoff!", "Takeoff detected"; vehicle_local_position z = −2.12 m, nav_state 4 (loiter)
px4-commander land    → "Landing at current position", "Landing detected", "Disarmed by landing"
```

✅ Attach, home set, takeoff and land all pass. ⚠ **Not verified:** that "the pad is visible in
the GUI". I ran headless and cannot see a screen. Run `start_world.sh --gui` to check it yourself.

### ⚠ Two "verified facts" that turned out wrong on this machine

These matter for Tasks 9 and 11.

**1. Gazebo odometry is NOT relative to the spawn pose.** CLAUDE.md and plan line 117 say
"Odometry is relative to the spawn pose… True world pose = spawn pose ∘ odometry pose".
I tested with a yawed spawn (drone `6 4 0.24 0 0 0.7`, pad `1 2 0.04 0 0 0.5`):

```text
/model/x500_0/odometry   position (6, 4, −0.0157)   orientation z=0.342898 w=0.939373  (= yaw 0.7)
/world/.../pose/info     x500_0   (6, 4, −0.0156)   orientation z=0.342898 w=0.939373
                         landing_pad (1, 2, 0.04)   orientation z=0.247404 (= yaw 0.5)
```

- **Odometry = the model's world pose:** absolute x, y and yaw. The z ≈ −0.016 is not "relative to spawn" either. `x500_base` has a model-level `<pose>0 0 .24</pose>`, so `base_link` is **0.24 m above the `x500_0` model frame**. With the skids resting (0.227 m below `base_link`), the model origin sits at about −0.013 m.
- **For Task 9:** `T_W_bodyFLU = T_W_model(odometry) · Translation(0, 0, 0.24)`. Do **not** compose with the spawn pose, or every position doubles.

**2. `PX4_PARAM_NAV_DLL_ACT=0` did not take effect.**
- First clean run: the variable was in the px4 process environment (checked in `/proc/<pid>/environ`), and rcS applies `PX4_PARAM_*` with `param set` before the airframe. Yet `px4-param show NAV_DLL_ACT` returned **2**, and arming was denied ("No connection to the GCS").
- Second run: non-default values via env **do** work. `PX4_PARAM_COM_OF_LOSS_T=0.5` and `PX4_PARAM_COM_RCL_EXCEPT=4` both applied.
- What fails is setting a param to its **firmware default** (NAV_DLL_ACT's is 0) when the airframe then runs `param set-default NAV_DLL_ACT 2`. I did not finish tracing why in `parameters.cpp`.
- **Workaround that works:** set it at runtime after boot with `px4-param set NAV_DLL_ACT 0`. Task 11's `start_px4.sh` should do that, and then check the value with `px4-param show`.

**Side effect I caused, then cleaned up:** the runtime `param set` and the env params were
*autosaved* into PX4's SITL `build/px4_sitl_default/rootfs/parameters.bson`. That would have
silently changed your SITL runs (no GCS-loss failsafe, RC loss ignored). I reset
`NAV_DLL_ACT`, `COM_RCL_EXCEPT` and `COM_OF_LOSS_T` and ran `param save`. `param show -c` is back to
calibration IDs, flight counters and `SYS_AUTOSTART` only. `COM_FLIGHT_UUID` and `LND_FLIGHT_T_LO`
moved forward by my test flights, as they do on any flight. Anything that sets params at
runtime in the future should `param reset` + `param save` on exit.

**Yaw convention, confirmed on real PX4:** Gazebo yaw 0.7 rad → PX4 heading 48.2°
(expected 90° − 40.1° = 49.9°). The 1.7° gap is EKF/magnetometer settling, not a convention error.

**Housekeeping:**
- Before starting anything I checked that no sim of yours was running.
- I stopped everything I started, by PID. Note that `pkill -f <pattern>` matches the shell that runs it and kills it (exit 144). Kill by PID.
- I also verified that `colcon test-result` really returns 1 when a test fails (fed it a failing JUnit file), so the README's advice is correct.

**Suite after Task 8:** `kipa_sim` 33/33 (28 gtests + asset check, plus result files), `landing_core` 72/72.
