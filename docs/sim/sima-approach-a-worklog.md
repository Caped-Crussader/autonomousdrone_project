# `sima` branch worklog — simulation pipeline, approach A, Tasks 1–12

This is a running record of what Claude did on the `sima` branch, so you can compare
it against your own parallel work. It is updated in the same commit as each task.

> **Session 2 (2026-12-21) added Tasks 9 and 10.** Jump to
> [Session 2](#session-2-2026-12-21--tasks-9-and-10). It also corrects two things in
> Task 7's sensor model (jitter units, σ vs distance); see Task 9.
> **2026-12-22:** the final review of Tasks 9–10 found a critical bug and changed the landing
> controller. Its results, and every claim below that turned out wrong (marked ✎), are in
> [Final review of Tasks 9–10](#final-review-of-tasks-910-and-the-fixes-2026-12-22). The new pass
> rule for S3 (Task 12) and its flights are in [S3 pass rule](#s3-pass-rule-from-three-fault-flights-2026-12-22).
> **Session 4 (2026-12-22) added Task 11**, the one-command launch: see
> [Task 11](#task-11--landing_bringup-one-command-sim-launch-2026-12-22).
> **Session 5 (2026-12-22) added Task 12**, the automatic scenarios, and one change to the landing
> behaviour that needs sign-off: see [Task 12](#task-12--automated-scenarios-s1s5c-and-evaluator).

- **Plan:** [`docs/superpowers/plans/2026-12-05-simulation-pipeline.md`](../superpowers/plans/2026-12-05-simulation-pipeline.md), Tasks 1–8 (session 1), 9–10 (session 2), 11 (session 4) and 12 (session 5).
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
| advisor (a second model reviewing my transcript) | Consulted before starting, where it flagged the git-staging trap, the `colcon test` exit-code trap and the jitter conflict in Task 7. Consulted again before finishing, where it found the stale-data COMMIT entry (fixed in `ceda378`). |
| `superpowers:systematic-debugging` | Task 5's failing `MovingPadTracksVelocity`: a Monte-Carlo run over 300 seeds before any change showed the filter is consistent and the plan's tolerance is the problem. |
| `feature-dev:code-reviewer` (plugin agent, Opus) | The final whole-branch review: 7 important findings, 7 minor. See "Final review". |
| `superpowers:receiving-code-review` | Verifying each review claim against the code before fixing it. |
| `security-guidance` (plugin hook) | Flagged `start_world.sh`'s predictable `/tmp` fallback, fixed in `9cd4f41`. It also warned about stdlib XML parsing in `test_world_assets.py`, which does not apply to our own repo files. |
| `claude-md-management:revise-claude-md` | Updating `CLAUDE.md` (git-ignored, local only) with this session's findings. |
| `superpowers:finishing-a-development-branch` | Presenting the merge / PR / keep options at the end. Nothing pushed or merged. |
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

**GREEN:** `./build/landing_core/test_gate` → `[  PASSED  ] 12 tests.` ~~No compiler warnings.~~ **Correction (final review):** that claim was wrong. `test_gate.cpp` had a dangling-`else` warning that showed only in the RED build, whose output I had filtered for link errors. It is fixed, and a clean rebuild now has 0 warnings.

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
6. ~~**TOUCHDOWN** emits `Disarm` every step until `!armed`, then goes to IDLE. It does not check the mode, because disarming on the ground is always safe.~~ **Reversed by the final review (#4):** TOUCHDOWN now also goes to IDLE on Offboard loss. See "Final review" below.
7. **TRACK→COMMIT also requires a fresh estimate** (`estimate_valid && age ≤ estimate_fresh_s`). This is stricter than the plan, in line with process.md's "entry conditions are strict". In HOMING/TRACK without a fresh estimate, the command is `HoldPosition`.
8. **PI details:**
   - The integral is used first, then updated (`∫e += e·dt`, dt clamped to [0, 0.1] s). On the first step after a state change the output is therefore exactly `kp·e`.
   - The integral is clamped per axis to ±`i_limit`.
   - `kp·e + ki·∫e` is clamped by **vector norm** to `vrel_max`, which keeps the direction. The plan's "clamp(…, ±vrel_max)" didn't say per-axis or norm.
   - COMMIT uses `kp·e` with no integral. RECOVER keeps the `v_pad` feed-forward and climbs at 0.5 m/s.
9. ~~**Not implemented: process.md's "descend only while |v_rel_xy| is small" in TRACK.**~~ **Reversed by the final review (#3):** the spec is binding where the plan is silent, so TRACK now holds altitude while `|v_rel_xy| ≥ track_descent_vrel_max_m_s` (0.3 m/s).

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
5. **InjectFault constants** are duplicated as `kFaultDegrade=1` and `kFaultDropout=2` (pre-flight ruling 1). DEGRADE ignores `duration_s`. **Changed by the final review (#7):** `injectFault()` now returns whether the fault was accepted, instead of silently dropping it.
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

---

## Final review of Tasks 1–8 and the fixes

**How it ran.**
- **Reviewer:** the plugin agent `feature-dev:code-reviewer`, on Opus, read-only. It got the plan's Review Focus verbatim and the whole branch diff (`7942835..f4386cc`), and was told to weigh every ruling above.
- **Verdict:** "with fixes". No critical issues, 7 important, 7 minor, and 12 items it declined to judge.
- **Fix process:** I loaded `superpowers:receiving-code-review` and checked each claim against the code before changing anything. Every fix then went through test-first: a test that reproduces the finding, watched fail, then made to pass, then the whole suite.

### Findings and what I did

| # | Finding (verified?) | Action | Test (RED → GREEN) | Commit |
|---|---|---|---|---|
| 5 | `start_world.sh` committed **non-executable** (`core.filemode=false`; index `100644`) ✔ | `git update-index --chmod=+x` | index `100644` → `100755` | `e384aa9` |
| sec | `start_world.sh` used **`${XDG_RUNTIME_DIR:-/tmp}/kipa_worlds`**, a predictable shared path when XDG is unset (security hook) ✔ | use XDG only if it is an existing dir **owned by you**; otherwise a fresh `mktemp -d`, removed on exit | `test_start_world.sh`: 4 fails → pass (fake `gz` as an exported bash function) | `9cd4f41` |
| 4 | **TOUCHDOWN ignored Offboard loss** and kept sending `Disarm` to a pilot who had taken over ✔ (reverses Task 6 ruling 6) | TOUCHDOWN → IDLE on `!armed \|\| !offboard_active` | `Fsm.ModeLossFromEveryActiveState` (+TOUCHDOWN) | `887b4d9` |
| 2 | **Descent continued for up to 0.3 s on rejected data.** `sixdof_trusted` lingers for `lost_s` after the last accepted sample, e.g. during a DEGRADE variance ramp: ~0.24 m at 0.8 m/s, against S3's 0.10 m limit ✔ | new `descent_fresh_s` = 0.06 s: HOMING/TRACK descend only while the estimate is that fresh | `Fsm.NoDescentOnStaleEstimateWhileStillTrusted` | `887b4d9` |
| 3 | **TRACK descended while drifting.** process.md §8 says "and while \|v_rel_xy\| is small" ✔ (reverses Task 6 ruling 9) | new `track_descent_vrel_max_m_s` = 0.3 | `Fsm.TrackHoldsAltitudeWhileDrifting` | `887b4d9` |
| 8 | **TRACK→COMMIT accepted an estimate up to 1.0 s old** (found by the advisor, same area as #2). COMMIT has no abort, and S3 does not measure descent *inside* COMMIT (plan line 793), so nothing downstream would catch it | the COMMIT entry also requires `estimate_age_s ≤ descent_fresh_s` | `Fsm.NoCommitOnStaleEstimate` | `ceda378` |
| 7 | **`injectFault()` returned void** and silently dropped faults, so Task 9 couldn't answer `accepted` and a scenario could pass with no fault ✔ | returns `bool`. DEGRADE only while NORMAL with 6DOF; DROPOUT needs `duration_s > 0`; `jump_m ≥ 0`; nothing pending; unknown kinds refused | `FailureSignature.InjectReportsAcceptance` (RED = compile error, void→bool) | `ded9e7e` |
| 6 | **`env.sh` silently misconfigured under zsh**, your shell. Reproduced: `KIPA_WS=/tmp`, `KIPA_REPO=/`, no ROS, return code 0 ✔ | finds its own path in bash and zsh, sources `setup.bash` or `setup.zsh` to match, refuses `sh` with a message | `ros2_ws/tests/test_env.sh`: 8 fails → pass | `6e7b6c1` |
| (declined #1) | The reviewer set aside "NaN inputs" as the wrapper's job. I traced it: **the gate accepted a NaN/Inf position as the very first sample** (no estimator yet, so no innovation check), which would initialise the Kalman filter with NaN | the gate rejects any non-finite position or attitude | `Gate.RejectsNonFiniteSample`: 3 Accepts → pass | `7e6b069` |
| hygiene | 3 compiler warnings in my own test code (dangling `else`; a GCC 13 Eigen false positive). They showed only in RED builds, whose output I had filtered | fixed. A **clean rebuild of both packages now has 0 warnings** | — | `ded9e7e`, `7e6b069` |

**Suites after the fixes:** `landing_core` **76/76**, `kipa_sim` **36/36**, `tests/test_env.sh` OK, the Task 1 check is still `1`, and 0 compiler warnings.

### ⚠ Decision needed from you before Task 10 (finding #1, not fixed in code)

**The 5 cm σ gate rejects every 6DOF sample above ~4 m, and the homing floor is 5 m.**
- HOMING never descends below 5 m, so it can never reach TRACK, and after 10 s it goes to EXIT.
- Task 10 Step 3 and S2 will EXIT every time, and S5c can't be told apart from a nominal run.
- Verified:

```text
d = 4.0 m   reported sigma 0.04987  passes          (sim: biasSigmaPos = 0.0125·d, 2^-16-quantized)
d = 4.002 m reported sigma 0.05002  REJECTED
d = 5.0 m   reported sigma 0.06250  REJECTED
real sensor, worst axis (fact-check C3: 3.1 cm at ~2.1 m) crosses 5 cm at ~3.4 m
```

This is **not a sim artifact**: the real sensor's numbers imply an even lower cutoff. The
gate, the model and the FSM each implement their spec or plan value correctly; the *values*
contradict each other, and the gate is shared with hardware. Options:

- **(a)** Lower the homing floor below the cutoff (e.g. 3.0–3.5 m). Simple, but it means more bearing-only descent.
- **(b)** Make the σ gate distance-relative, e.g. `max(0.05, k·d)`, while still catching the 15–89 cm failure variances.
- **(c)** Gate relative to the expected σ at that distance (`biasSigmaPos`-style).

Whichever you pick, record it in `landing.yaml`, process.md and the plan.

### Rulings on what the reviewer declined to judge

These are also in the ledger.

| Item | Ruling |
|---|---|
| NaN/Inf in FSM inputs | **Partly a finding.** The gate is fixed (see table). FSM-level input validation stays with the Task 10 wrapper. |
| COMMIT has no timeout if `landed` never comes | Stands. The spec says "no abort below this point", and mode loss still returns to IDLE. Task 12 should flag a long COMMIT. |
| The Kalman filter treats a slowly correlated bias as white noise | Stands for Tasks 1–8 (the plan's model, plus the 1 cm floor). Measure the filter's consistency (NEES) on the fake in Task 12. |
| `env.sh` executed instead of sourced | Stands. It now also refuses unsupported shells. |
| Two `start_world.sh` runs at once | Stands. Runs are sequential, and two gz servers would also need separate `GZ_PARTITION`s. |
| Fade-band flicker at 0.20–0.245 m | Stands. That is inside the blind COMMIT band by design. |
| Independent position and attitude bias | Stands. Task 9's fidelity check is where to measure the correlation. |
| `TimeBuffer` O(n) lookup | Stands (≤ ~500 samples). |
| PX4 velocity lag below the floor or commit height | Stands, for Task 12 tuning. **Note:** stopping from 0.8 m/s takes ~0.1 m, so S3's 0.10 m limit may force a lower `track_descent_max`. |
| `.gitignore` lists `CLAUDE.md` | Your choice, flagged to you. |
| The worklog has absolute paths | Stands (documentation). |
| `var_att` units | The reviewer verified rad². No action. |

### Deferred minors

I did not fix these; you decide.
- `start_world.sh` runs `gz sim` as a child, not via `exec`, so killing the script's PID orphans the gz server.
- Gate settling counts passes that are not consecutive (process.md says "20 consecutive"), and `reset()` clears post-gap settling.
- `covPosNed` omits the attitude contribution, `|p_MS|·σ_att`, about 3.5 cm at 5 m.
- `mahalanobisSq()` on an uninitialised filter returns a real number instead of NaN.
- The default `DRONE_POSE` z of 0.24 drops the drone ~0.25 m at spawn, because the model origin is 0.24 m below `base_link`. Use ~0.
- `Estimator.StaticConverges` relies on one seed (67 % of seeds pass).
- *(Resolved by #7: a DROPOUT with `duration_s ≤ 0` is now refused.)*

### For Tasks 9–14 (from the review, plus my own findings)

1. **Fix the plan before Task 9.**
   - Plan line 117 and Task 9 line 673 say "`T_W_body = spawn_pose ∘ odom_pose`", and line 679's check says "drone_odom + spawn z". Both assume spawn-relative odometry, which **doubles positions**. The correct form is `T_W_body = T_W_model(odom) · Translation(0, 0, 0.24)`.
   - Add a unit test for that adapter: RoundTrip starts from `T_W_body`, so it doesn't cover it.
   - I have **not** edited the plan, because you have uncommitted edits in it and are working from it.
2. **Task 9 node:**
   - `static_assert(kipa_sim::kFaultDegrade == InjectFault::Request::DEGRADE)` (and the same for DROPOUT).
   - Pass `truth.t = t_frame − latency_s`, because `Frame.t` adds the latency back.
   - Answer `accepted` with `injectFault()`'s result.
3. **Task 10 `landing.yaml` must carry the new FSM fields** `descent_fresh_s` (0.06) and `track_descent_vrel_max_m_s` (0.3). The final review added them, and neither the plan nor process.md lists them yet.
4. **Task 11 `start_px4.sh`:**
   - Set `NAV_DLL_ACT` at runtime and verify it (the Task 8 finding).
   - Run against an isolated or reset `parameters.bson`, because runtime `param set` autosaves into `~/Code/PX4-Autopilot`.
   - Commit the script with `git update-index --chmod=+x`.
5. **After a 3 s gap, the χ² gate does not catch a relock jump.** With the plan's Q, σ_r grows to ~0.18 m per axis over the gap, so a 0.355 m jump has maha² ≈ 4 < 11.345. The 20-sample settle (53 ms) is then the only defence. Check this explicitly in S3.
6. **1668 bearings at 380 Hz** will pull the filter toward 1668, which is 0.29 m off the pad centre. Correct for the offset with the pad heading, or decimate the bearings or inflate their covariance.
7. **Fidelity:** the real log's other two relock episodes (13 cm jumps) may have had no 3 s gap. The fake's DEGRADE always ends in LOST, so check the log and add a "jump without gap" variant if needed.

**Also harmless, but you'll see it:**
- `colcon build` prints a `colcon-override-check` warning about `landing_core`. That happens because `env.sh` sources `ros2_ws/install/setup.bash`, so colcon sees the workspace's own previous install as an underlay while it rebuilds. It is safe in this setup.
- Piping `ros2 interface show` into `head` prints a harmless `BrokenPipeError`.

**Process note:** the progress ledger (`.superpowers/sdd/…`) is kept, not deleted, so Tasks 9–14 can resume from it.

---

## After the review: plan corrections and the σ-gate analysis

### Plan corrected (`d7527ec`, at your request)

Every place in the plan that relied on the two measured-wrong facts:

- **Odometry is absolute, not spawn-relative.** Fixed in the verified-facts list and in Task 9. Task 9's parameters, world-pose rule and Step 2 check now use `T_W_body = T_W_model(odom) · Translation(0, 0, 0.24)` (new parameter `base_link_in_model`, instead of `drone_spawn_pose`), and ask for a unit test of that adapter. `drone_spawn_pose` was dropped from `sim.launch.py`'s arguments; it is only needed for `start_world.sh`.
- **`NAV_DLL_ACT` has to be set at runtime.** Fixed in the params table, the Task 8 Step 3 command, Task 10 Step 3, Task 11 `start_px4.sh` and Task 12 `px4_params`. `start_px4.sh` sets the param after boot and verifies it, and resets and saves on exit. It must also be committed executable.

The plan's interfaces are also synced with the code the final review changed:
- the gate's non-finite check;
- `FsmConfig.descent_fresh_s` and `track_descent_vrel_max_m_s`;
- TOUCHDOWN leaving on mode loss;
- COMMIT entry requiring freshness;
- `injectFault()` returning `bool`;
- `pos_bias_scale`;
- the smooth bias with second-difference jitter;
- and Task 8 Step 2's expectation of 4 lines.

All 23 edits were made with exact-match replacements. I staged only my changes, so your line-4 edit is still unstaged.

### σ gate vs homing floor: what the real log says

Source: `Raw/raw_csv/pose_6dof.csv`, 35 606 poses, sensor-to-pad distance d = 0.67–2.81 m. "Healthy" means more than 1 s from any of the log's 3 failure episodes.

| d band | healthy worst-axis σ, median | p99 |
|---|---|---|
| 0.6–1.0 m | 0.8 cm | 0.9 cm |
| 1.0–1.4 m | 1.0 cm | 1.6 cm |
| 1.4–1.8 m | 1.7 cm | 2.1 cm |
| 1.8–2.2 m | 3.0 cm | 7.8 cm |
| 2.2–2.6 m | 3.3 cm | 6.8 cm |

The failures are 3 episodes, all at d = 1.94–2.78 m, with peak σ of 15, 66 and 89 cm.

| Gate rule | Healthy samples rejected | Failure samples rejected | Threshold at the 5 m floor |
|---|---|---|---|
| fixed 5 cm (current) | **6.2 %** | 100 % | 5 cm |
| max(5 cm, 2.5 cm/m · d) | 5.3 % | 100 % | 12.5 cm |
| **max(5 cm, 3 cm/m · d)** | **2.65 %** | **100 %** | **15 cm** |

What the data shows:
- **The fixed 5 cm gate is the wrong shape.** It already throws away 6 % of *healthy* samples indoors at ≤ 2.6 m, because healthy σ grows with distance.
- **A distance-scaled gate catches every real failure and rejects fewer good samples.** Below 1.7 m it is identical to today's rule, so the precision near the ground (commit at 0.35 m, σ ≈ 0.8 cm) is unchanged.
- **The log stops at 2.8 m.** Extrapolating the healthy median to 5 m gives 6.8 cm with a linear fit, but **16.9 cm** with a quadratic fit, which fits better (rms 0.25 vs 0.42 cm). If the quadratic is right, the real sensor at 5 m overlaps the failure range, and no σ threshold can separate them there.
- **The sim may be easier than reality at range.** Its `biasSigmaPos` is linear (1.25 cm/m) and isotropic, while the real worst axis grows faster and is anisotropic. That is Review Focus #1.

**Recommendation:**
1. Make the variance gate distance-scaled: reject if √max(var) > max(`sigma_pos_max_m`, `sigma_pos_rel_per_m` · |p_MS|).
   - Start at `sigma_pos_rel_per_m` = **0.03**, roughly the p99 of healthy σ/d in the log.
   - In `GateConfig` the default is 0 (today's behaviour); the sim's `landing.yaml` sets 0.03.
   - Keep the homing floor at 5 m for now.
2. Have the §9 outdoor height sweep record per-axis σ at 3–8 m. From it, set three things:
   - the gate's rate;
   - the homing floor: the lowest height where ≥ 99 % of healthy samples pass;
   - the sim's `biasSigmaPos` (per axis, and quadratic if the data says so).
3. Until then, keep scenario S5c (no 6DOF above the floor). It proves the FSM exits safely if reality turns out worse.
4. Process.md §6 is a "decided" section, and the gate is shared with hardware, so get the team's sign-off before this reaches `main`.

Why not the other options:
- **Lowering the floor** would need ~2–2.5 m to have reliable 6DOF with a fixed 5 cm gate. That means bearing-only descent nearly to the ground (bearing σ = 0.05·h + 0.3 m), and losing the 6DOF pad-velocity estimate that the moving pad needs.
- **Gating against `biasSigmaPos`** would tie a hardware gate to the *sim's* noise model. Option 1 is the same idea, with a parameter fitted to real data.
- **Longer term:** a detector that compares each σ with its own recent baseline, flagging a jump of 2–3× within ~0.1 s, would catch the inflation onset at any distance. Revisit it with the outdoor data.

### Gate setting implemented (`8e92ed0`, at your request)

- **What:** `GateConfig.sigma_pos_rel_per_m`. The position-variance limit is now
  `max(sigma_pos_max_m, sigma_pos_rel_per_m · |p_MS|)`.
- **Default:** **0**, which keeps exactly the fixed 5 cm limit of process.md §6 and today's behaviour. All 13 existing gate tests still pass unchanged.
- **The sim's value:** 0.03 is meant to go in `landing.yaml` (Task 10/11); the plan now lists it there.
- **Tests (RED → GREEN).** For an honest RED I added the field first without using it.
  - `Gate.DistanceScaledVarianceThreshold`:
    - the default rejects the fake's healthy 6.25 cm at 5 m;
    - with 0.03 it accepts that sample and rejects 16 cm at 5 m (limit 15 cm);
    - near the ground the 5 cm floor still applies (4 cm accepted, 6 cm rejected at 1 m);
    - a real-size 15 cm failure at 2.8 m is still rejected (limit 8.4 cm).
    - RED: `Accept` expected, `RejectVariance` returned.
  - `FakeThroughGate.HomingFloorNeedsScaledGate` (in `test_roundtrip`) sends the fake sensor's poses at the 5 m homing floor through the real gate: **0 % accepted at 0, ≥ 99 % at 0.03.** RED: "actual: 0 vs 0.99".
- **Suites:** `landing_core` 77/77, `kipa_sim` 37/37, 0 compiler warnings.
- **Plan synced:** the starting thresholds, Task 4's `GateConfig` and check list, and Task 11's `landing.yaml`.
- **Not touched:** **process.md §6**. Changing the spec is a team decision, since the gate is shared with hardware.

---

# Session 2 (2026-12-21) — Tasks 9 and 10

Your request: "start tasks 9-10 … document everything thoroughly". This part of the worklog
is written as I go, in the same commits as the code.

## How I worked in session 2

| What | Used for |
|---|---|
| `superpowers:executing-plans` | Continued the same progress ledger (`.superpowers/sdd/…/progress.md`, git-ignored). `task-start` printed each task's brief; every deviation got a "ruling". |
| `superpowers:test-driven-development` | Every C++ change: tests first, build, **watch them fail**, then implement. A test that passed on its first GREEN run was mutation-tested. |
| `superpowers:verification-before-completion` | Nothing is marked done without the real command output. The numbers below are copied from it. |
| advisor (a second model reviewing my transcript) | Consulted before writing any code. It confirmed my suspicion about Task 7's jitter units, told me to fix the σ comparison statistic **before** flying, proposed the headless substitutes for QGC, and listed the Task 10 pitfalls (no `predict()` in the timer, bearing decimation, `landing.yaml` location). |
| `superpowers:systematic-debugging` | Two surprises in Task 9 (below): a "1 m hover" that was really at 2.8 m, and a bag with no metadata. In both I found the cause before changing anything. |
| Context7 (plugin) | Looked up the `ros_gz_bridge` YAML keys. It has no entry for `ros_gz`, so I read the keys out of the installed `libros_gz_bridge.so` instead. |
| `distrobox enter px4 -- …` | Every build, test and SITL command ran inside the container. |

**Things I deliberately did not touch:**
- **`~/Code/PX4-Autopilot`.** Every SITL run used a private PX4 working directory (`px4 -d -w <run dir>`, see `tools/sitl_headless/`). I checked after the runs that `rootfs/parameters.bson` (md5 `424064a9…`) and `dataman` are byte-identical, and that no new log folder appeared.
- **Your simulations.** Before every session I checked that no Gazebo, PX4, agent or ROS launch of yours was running, and that UDP 8888 was free.
- **`process.md`.** It is the team's spec.

## Task 9 — `fake_kipa_node`, bridge, fidelity check

**Files:**
- New in `ros2_ws/src/kipa_sim/`:
  - `include/kipa_sim/fake_kipa_core.hpp`, `src/fake_kipa_core.cpp`, `test/test_fake_kipa.cpp` (the ROS-free core);
  - `src/fake_kipa_node.cpp`, `config/bridge.yaml`, `launch/fake_kipa.launch.py`;
  - `scripts/fly_pattern.py`, `FIDELITY.md`.
- New elsewhere: `tools/sitl_headless/{README.md,session.sh,check_step2.py}`.
- Modified:
  - `kipa_sim`'s `sensor_model.{hpp,cpp}`, `test_sensor_model.cpp`, `test_roundtrip.cpp`, `CMakeLists.txt`, `package.xml`, and the `worlds/kipa_landing.sdf.in` comment;
  - `tools/falcon_log_analysis/run_all.sh` and `pose_stats.py`;
  - the plan (Task 7 text synced).

### 1. Two corrections to Task 7's sensor model (found before the fidelity flight)

I ran the real-log tool on `Raw/raw_csv` first, to know what the fake has to match. That
showed two problems, which the fidelity gate would have caught after a wasted flight.

**(a) Jitter was ~2.4× too smooth (Task 7 Ruling 1 was half wrong).**
- `pose_stats.py` prints the jitter line as `pos 2nd-diff std/sqrt6 (mm) [0.348 0.537 0.652]`. That is exactly fact-check C3's "0.35–0.65 mm". So C3's number is the std of the second difference **divided by √6**, which for white noise is the white σ itself.
- Task 7 read it as the raw second-difference std, and divided by √6 again. The fake's white σ was therefore 0.5/√6 = 0.20 mm.
- **Fix:** `jitter_pos_m` and `att_jitter_deg` are now white σ (no /√6).
- **Test:** `Noise.JitterSmall` now computes the tool's own statistic and requires [0.3, 1.0] mm, the band Task 9 Step 4 uses.
  - RED: `actual 0.000203 / 0.000204 / 0.000215 vs 0.0003` on the three axes.
  - GREEN: the fidelity flight measured (0.498, 0.499, 0.496) mm.
- **What still stands from Ruling 1:** the *smooth* bias. On the correct statistic the plan's single-OU bias gives ~0.9 mm at 1 m, against 0.35–0.65 mm in the log. The smooth bias plus 0.5 mm white gives 0.5 mm.

**(b) σ vs distance did not match the log, so I fixed the comparison statistic before flying.**
- **The problem.** The plan's `biasSigmaPos = max(0.007, 0.0125·d)` was +47 % at 0.6–1.0 m and +31 % at 1.0–1.4 m against the real log. Task 9 Step 4 allows ±30 %.
- **The spec.** process.md §10 says "~0.7 cm at < 1.2 m … scaled from measured points".
- **The fix.** σ(d) is now a table (`SensorModelConfig::sigma_table_d_m` / `sigma_table_m`), linear between points, constant below the first, and continuing the last segment's slope beyond the last.
- **The defaults** are the real log's **healthy worst-axis medians** per 0.4 m band:

  | d (band median) | 0.920 m | 1.076 m | 1.497 m | 2.028 m | 2.281 m |
  |---|---|---|---|---|---|
  | real σ, worst axis | 0.78 cm | 1.03 cm | 1.70 cm | 2.92 cm | 3.34 cm |
  | (2⁻¹⁶ variance steps) | 4 | 7 | 19 | 56 | 73 |

  - **Healthy** means more than ~1 s from any σ > 10 cm episode. ✎ This reproduces session 1's σ-gate table except at 1.8–2.2 m (2.92 cm here, 3.00 cm there): my filter also drops the second around a fourth, 14.6 cm blip.
  - **Quantization trap.** Those medians are exact 2⁻¹⁶ variance levels, and the model floors σ². A table value of exactly 0.78 cm would report 3 steps, i.e. 0.68 cm, 13 % low. So each table value sits in the middle of its step, `sqrt((k + 0.5)·2⁻¹⁶)`, and the floored report equals the real median.
  - **Worst axis, isotropic.** The gate tests the worst axis, so the fake uses that value on all three axes. On the log's smaller axes it is noisier than reality, which is the conservative direction (Review Focus #1).
  - **Beyond 2.3 m there is no healthy real data.** The extrapolation, 1.63 cm/m and 7.8 cm at 5 m, is an assumption until the §9 outdoor sweep. A fixed 5 cm gate now rejects the fake above ~3.3 m (it was ~4 m), close to the real worst-axis estimate of ~3.4 m. With the sim's `sigma_pos_rel_per_m` = 0.03 the 5 m limit is 15 cm, so the fake's poses still pass there. `FakeThroughGate.HomingFloorNeedsScaledGate` still passes.
- **Tests:**
  - `Noise.ReportedSigmaMatchesLog` was rewritten. It expects exact variance steps: 4 and 56 at the table points, 12 between them, 4 below the table, and 397 at 5 m. Those were hand-computed with python, not with the code.
  - New `Config.RejectsBadSigmaTable` covers a malformed table (< 2 points, unequal lengths, d not increasing, σ ≤ 0): the constructor throws.
  - RED: the plan formula gave 8 steps at 0.92 m, and nothing threw.

### 2. The ROS-free core: `fake_kipa_core`

All of the node's logic sits in the ROS-free library, so it can be unit-tested. The node only
converts messages.

| Piece | Behaviour (tested) |
|---|---|
| `bodyFromModelOdom` | `T_W_body = T_W_model · Translation(0, 0, 0.24)`, with the offset in **model** axes, so it tilts with the airframe. The test rolls the model 10°: base_link must land at (6, 3.958324, 0.220654). Composing in world axes would give (6, 4, 0.2243). |
| `FrameClock` | 380 Hz grid frames in (t_prev, t]. 250 Hz odometry for 1 s gives exactly frames 1…380. The first call emits nothing. Time going backwards (world reset) restarts the grid. After a long gap only the newest 38 frames (0.1 s) come out. |
| `PoseHistory` | Lerp/slerp in a short history, not just "the last two samples". With 250 Hz odometry and 2.63 ms latency, t_f − latency often falls *before* t_{k−1}. Outside the stored span it clamps. |
| `FaultSchedule` | `[trigger_h, kind, duration, …]`. An entry fires once, on the first time the height drops below the trigger after being at or above it, so never at take-off. A malformed list is a startup error. |
| `FakeKipa` | On each odometry sample it produces the frames, using the truth at **t_f − latency_s**, with stamp t_f exactly on the grid. The sensor height for the schedule is −p_MS.y of the truth. A moving pad uses interpolated pad odometry, and no frames are produced until the first pad pose. |

- **Tests:** `test_fake_kipa` has 13 tests, plus `RoundTrip.FakeMountMatchesLandingCore`. The fake and the controller each hold a copy of the vendor `R_BS`, and that test pins them equal.
- **RED** was a link failure, with every function under test undefined.
- **Mutation check.** Everything passed on the first GREEN run, so I broke two things on purpose. The original was restored byte-identical afterwards (md5 checked).

  | Mutation | Caught by |
  |---|---|
  | No latency (`t_truth = t_f`) | `FakeKipa.FramesShowTheTruthOneLatencyBeforeTheirStamp`, `FakeKipa.MovingPadUsesInterpolatedPadOdometry` |
  | Offset in world axes (`Translation · T`) | `Adapter.BaseLinkOffsetIsInModelAxes` |

### 3. Node, bridge, launch

- **`fake_kipa_node` parameters:**
  - every `SensorModelConfig` field, under the same name, including the σ table;
  - `base_link_in_model` [0,0,0.24], `pad_pose` [x,y,z,r,p,y], `pad_moving`, `mount_t_BS`, `beacons_file`, `csv_dir`, `fault_schedule`, `max_frames_per_odom`.
- **Published topics:**
  - `/falcon/pose6dof`, `/falcon/relative_angles`, `/falcon/fov_report`: `SensorDataQoS().keep_last(50)`. The stamp is the frame time t_f in sim time, and `valid` is always true.
  - `/falcon/heartbeat`: 1 Hz, reliable. `tracking_state` is INITIALIZING until the first frame, then RUNNING.
  - `/falcon/status`: reliable. The **real sensor's wording and codes**, from `Raw/raw_csv/status_messages.csv`: "Lost tracking, attempting to relocalize" (severity 2, layer 4, code 73) and "Locked on position" (severity 3, layer 4, code 18).
  - `/kipa_sim/fault_active`: published on change, reliable and transient-local, so a late subscriber gets the current value.
- **Service:** `/kipa_sim/inject_fault` returns `accepted` as `injectFault()`'s result. Two `static_assert`s tie `kFaultDegrade` and `kFaultDropout` to the generated `InjectFault` constants.
- **`bridge.yaml`** maps `/clock`, `/model/x500_0/odometry` → `/sim/truth/drone_odom`, and `/model/landing_pad/odometry` → `/sim/truth/pad_odom`.
  - The pad entry stays silent on the static world. Task 13 then has nothing to add.
  - `gz topic -l` shows both `/clock` and `/world/kipa_landing/clock`. I bridge `/clock`, which does not depend on the world name.
- **`fake_kipa.launch.py`** starts the bridge and the node. Its arguments are `pad_pose`, `pad_moving`, `csv_dir`, `fault_schedule`, `params_file`, `seed` and `use_bridge`.
  - An empty `fault_schedule` is not passed at all, because ROS cannot type an empty list as a double array.

### 4. Headless stand-ins for QGC

- **`kipa_sim/scripts/fly_pattern.py`** flies a waypoint pattern in PX4 Offboard *position* mode. All `/fmu/in` messages have `timestamp = 0`. Patterns:
  - `step2`: hover at 1 m, 1 m north, 1 m east, then an altitude sweep to 7 m;
  - `fidelity`: 16 waypoints at sensor heights 0.7–3 m with lateral offsets.
- **It places the sensor using ground truth.** The first version used PX4's start position, and its "1 m hover" was really at 2.82 m. That led to finding 1 below.
- **`tools/sitl_headless/session.sh`** starts the world, PX4 (private working dir), `NAV_DLL_ACT 0` at runtime, the agent, the fake launch, a bag and the pilot, then stops everything by process group. Usage is in its README.

### 5. Results

**Step 2: open-loop checks.** Run with the committed `session.sh` and `check_step2.py`, drone spawned on the pad.

| Check (plan) | Result |
|---|---|
| `ros2 topic hz /falcon/pose6dof` 375–385 Hz | **379.99 Hz** wall; 380.1 frames/s in sim time; RTF 1.000 ✅ |
| Hover ~1 m: `y ≈ −(z_base − 0.127 − 0.04)` within 0.05 m | Sensor at 1.008 m. Healthy samples: max error **2.31 cm** ✅. One spontaneous DEGRADE episode fell inside the window: 9.97 cm while the reported σ was 56 cm. That is the modeled failure, and the gate's variance check rejects it. |
| 1 m north → `z ≈ +1` | **+1.007 m** (truth +1.002) ✅ |
| 1 m east → `x ≈ +1` | **+0.989 m** (truth +0.995) ✅ |
| Altitude sweep: pose stops above ~5.8 m; 1668 still seen | Highest pose at sensor height **5.744 m** (small LEDs: 8.0 × 0.72 = 5.76 m); 1668 seen up to the top of the sweep (7.0 m) ✅ |

**Fault paths, live:**
- `ros2 service call … '{kind: 1, …}'` returns `accepted=True`; `kind: 7` returns `accepted=False`.
- `fault_schedule:="3.0 1 0  0.8 2 0.5"` fired DEGRADE at 3.000 m and DROPOUT at 0.799 m, both on the way down.
- The bag shows each episode as Lost → (3.0 s or 0.5 s) → Locked status messages.

**Step 3: `CSV_ONLY=1`.**
- RED first: with `CSV_ONLY=1` and BIN `none`, the old script ran step 01 and failed (`FileNotFoundError: 'none'`).
- GREEN: it exits 0, runs only 03–08, and prints "CSV_ONLY=1: skipped 01-02 and 09-15".
- On `Raw/raw_csv` it reproduces the fact-check: jitter (0.348, 0.537, 0.652) mm, `tan` 0.707 mrad, 1668 at (0.002, −0.0174, 0.2922).
- Two more fixes in the same file:
  - Relative paths now work. The script `cd`s into its own folder, so the CLAUDE.md example `run_all.sh my.bin my_csv_dir` used to fail.
  - It is committed executable. It was 100644, so the documented command gave "Permission denied".
- `pose_stats.py` now also prints the per-band σ table that the fidelity criterion needs.

**Step 4: fidelity. PASS on all four plan criteria; details in [`kipa_sim/FIDELITY.md`](../../ros2_ws/src/kipa_sim/FIDELITY.md).**
- `06_model_sel` picks `tan`.
- 1668 is triangulated at (0.000, −0.015, 0.290), against a truth of (0, −0.015, 0.29).
- σ per band: 0 %, 0 %, +24 %, +5 %, +1 %. **Close by construction**, see 1(b).
- Jitter: 0.50 mm.

The failure signature also looks like the real one:

| | Peak σ | Frozen samples | Silence | Fault rate |
|---|---|---|---|---|
| Fake | 61 cm | 95 | 3.003 s | 1 episode per ~90 s |
| Real log | ✎ 15–89 cm | 97 | 3.03 s | 3–4 episodes per ~94 s |

### 6. Findings (things that surprised me)

1. ✎ **PX4 SITL's height estimate is wrong on the ground, by a different amount every run, and right in the air.**
   - Measured against truth in five runs, at arming: −0.20, −0.31, −0.49, −1.79 and −1.85 m (z too negative). I first wrote "~1.8 m", from one run.
   - It is right to a few cm by the top of a 10 m climb, with no change in `z_reset_counter`. After landing it read −0.01.
   - PX4 latches **home** with that error, so `MIS_TAKEOFF_ALT=10` really climbed 9.9 to 11.4 m.
   - **Consequence for Task 10:** in the sim, a "pad altitude = home altitude" latched at arming can be 1.8 m wrong.
2. **Background jobs of a non-interactive bash ignore SIGINT.** My first session's SIGINT cleanup was a no-op, every process got SIGKILL, and `ros2 bag` left an mcap without `metadata.yaml`. `ros2 bag reindex` repaired it.
   - **Fix:** `setsid env --default-signal=INT …`.
   - Task 11 and 12 scripts need the same.
3. **`fault_active` is also true during *natural* loss:** on the ground, above ~5.8 m, and below 0.245 m. That is Task 7's definition (`mode != Normal`).
   - **For Task 12:** S3's `max_descent_while_fault_m` as written would count the bearing-only HOMING descent from 10 m, so S3 would always fail. Either the monitor ignores HOMING, or the fake separates "injected/spontaneous failure" from "out of view". I left it for Task 12. ✎ Now specified in the plan, see [S3 pass rule](#s3-pass-rule-from-three-fault-flights-2026-12-22).
4. **With seed 1, the spontaneous DEGRADE happens at the same frame on every run**, ~20 s after first lock, which put it inside the Step 2 hover each time. Task 12 should give every run its own seed.
5. **The fake fails less often than the one real log**: 1 vs 3–4 episodes per ~90 s. `degrade_rate_per_s` (1/60) is a parameter.

### 7. Rulings (Task 9)

Each one is: what I decided, why, and what it costs if I'm wrong.

1. **Jitter units corrected (reverses half of Task 7 Ruling 1).** `jitter_*` are white σ. *Cost:* the HF noise is 2.45× the previous fake, which equals the real log.
2. **σ(d) is a table of real healthy worst-axis medians, isotropic, with mid-step values.** The comparison statistic was fixed before flying. *Cost:* the noise beyond 2.3 m is an assumption (7.8 cm at 5 m), and the fake is conservative on the smaller axes.
3. **The node's logic sits in the ROS-free `fake_kipa_core`, with unit tests.** The plan lists only `fake_kipa_node.cpp`. *Cost:* none; more files.
4. **Truth is interpolated over a short history, clamped at the ends.** At most 38 frames per odometry sample; a backwards time step restarts the grid. ✎ *Cost:* I wrote "none"; the review showed two. A restart left the sensor model stuck in the old session's fault, and latencies above ~26 ms were silently clamped. Both fixed.
5. **`fault_schedule` fires once, on the first downward crossing after being above.** A malformed list fails at startup. A refused injection is logged at WARN and not retried. *Cost:* a refused fault makes a scenario test less, silently, unless the log is read. Task 12 should check it.
6. **Status, heartbeat and fault_active as described in section 3.** The real sensor's codes; "Locked" on the first lock too; the heartbeat on a 1 Hz wall timer. *Cost:* none.
7. **The pad-odometry bridge entry is added now**, rather than in Task 13. *Cost:* none.
8. **Headless substitutes for QGC:**
   - `fly_pattern.py`, truth-placed, instead of hand-flying;
   - `px4 -d -w <private dir>` instead of `make px4_sitl gz_x500`: the same binary, env and params, but a different working dir;
   - a ~100 s scripted fidelity flight instead of 60 s hand-flown.

   *Cost:* the motion is smoother and more level than hand-flying, so the attitude statistics are not comparable.
9. **The Step 2 height check is judged on healthy samples**, with the fault-episode number reported as well. *Cost:* none; both numbers are shown.
10. **`pose_stats.py` prints a per-band σ table**; this is additive output. *Cost:* none.
11. **`run_all.sh` resolves relative paths and is committed executable.** *Cost:* none.
12. **The plan's Task 7 text and the starting-thresholds note are synced with the corrected model.** *Cost:* none.
13. **`tools/sitl_headless/` is committed as reference tooling.** *Cost:* it overlaps Task 11/12, which supersede it.

---

## Task 10 — `landing_offboard` node (approach A)

**Files:**
- New package `ros2_ws/src/landing_offboard/`:
  - `package.xml`, `CMakeLists.txt`;
  - `src/px4_io.{hpp,cpp}` and `src/landing_controller.{hpp,cpp}`;
  - `src/landing_offboard_node.cpp`;
  - `test/test_px4_io.cpp` and `test/test_landing_controller.cpp`.
- New config: `ros2_ws/src/landing_bringup/config/landing.yaml`. Task 11 adds the package around it.
- New headless tools: `tools/sitl_headless/pilot_offboard_landing.sh` and `check_landing.py`.

### 1. Shape: a thin node around a tested ROS-free core

The plan lists only `px4_io` and the node. The node's job, though, is real logic:
- latency correction;
- time-buffer lookups;
- the gate → filter → FSM sequence;
- the bearing path;
- setpoint latching;
- the reset on engagement.

All of that went untested in the plan's layout. So it lives in `LandingController`
(`landing_controller.{hpp,cpp}`). That class depends only on `landing_core`, and it has 15
unit tests. The node only converts messages and publishes; `px4_io` builds the PX4 messages,
as the plan says.

### 2. What the controller does (as tested; includes the changes of the final review, ✎)

| Input | Behaviour |
|---|---|
| `/fmu/out/vehicle_attitude`, `vehicle_local_position_v1` | Stamped on receipt (`now()`) into 2 s `TimeBuffer`s. A message with any non-finite field is **dropped whole**. A change in `vxy_reset_counter` or `vz_reset_counter` calls `inflateVelocity()`. ✎ Every velocity is also integrated into a displacement. ✎ An EKF position, height or heading reset moves the latched hold, yaw and pad altitude by the same delta. |
| `/falcon/pose6dof` | t = stamp − `sensor_latency_s` (3 ms, process.md §7). q_NB and v_drone are interpolated at t; without them the sample is skipped. Then:<br>1. `padRelNed` and `covPosNed`;<br>2. advance the filter to t, **before** the gate, so the Mahalanobis distance is computed at the sample's time (✎ over the integrated displacement, not one velocity × gap);<br>3. the gate, with `reinit_allowed` = sensor height > `commit_height_m`;<br>4. Accept → initialize or update; Reinit → initialize. An accepted sample also latches the **pad altitude** (NED z of the pad top) and the **pad orientation R_NM**; ✎ both are forgotten when PX4 arms. |
| `/falcon/relative_angles` (1668) | At most one per `bearing_min_interval_s` (0.04 s; see ruling 5).<br>1. The ray starts at the **sensor**, not the body.<br>2. It is cut at the beacon's depth: the height comes from the 6DOF pad altitude, ✎ before that from the home altitude (spec) or the EKF origin (sim), see ruling 6; **1668's 0.29 m offset** is removed once R_NM is known (process.md §5).<br>3. Staleness and innovation gates (process.md §6).<br>4. An accepted bearing keeps `bearing_fresh` true ✎ for 0.1 s. It is fused only while 6DOF is **not** trusted; while 6DOF is trusted it is a consistency check, run on a copy of the filter. That is what lets TRACK → HOMING work when 6DOF drops. |
| 50 Hz tick | 1. Builds `FsmInputs`. `r_N` is extrapolated **read-only**, ✎ `r + v_pad·Δt − ∫v_drone dt`: the filter is never advanced to "now", so a later sample with an earlier stamp still lands at its own time.<br>2. On IDLE → SEARCH, the estimate is discarded and the gate reset if the estimate is older than `estimate_fresh_s`.<br>3. Setpoint: a **Velocity** command becomes a velocity setpoint (a non-finite one falls back to a hold); ✎ TOUCHDOWN keeps descending at 0.35 m/s until disarmed; anything else is a position hold.<br>4. The hold position and yaw follow the drone ✎ **unless PX4 is armed and in Offboard**, so neither engaging nor arming jumps to an old point. Then they are latched, and the hold re-latches when velocity control ends.<br>5. ✎ `Disarm` and `SetModeHold` are repeated every 0.5 s until they have taken effect.<br>6. ✎ If the clock jumps back by more than 0.1 s, everything learned so far is discarded. |

### 3. Tests (TDD)

- **RED.** Both test binaries compiled and failed to link: every `LandingController` and `px4_io` function was undefined.
- **`test_px4_io`.** The plan's four tests (`TimestampsZero`, `VelocityModeFlags`, `HoldModeFlags`, `SetModeHoldParams`) plus `DisarmParams`. All 5 pass.
- **`test_landing_controller`.** 15 tests, which drive the real gate, filter and FSM:

  | Test | What it pins |
  |---|---|
  | `PoseInitialisesAtTheLatencyCorrectedStamp` | The filter starts at 0.997 s for a 1.000 s stamp, with r exact. |
  | `PoseWithoutPixhawkDataIsSkipped` | No attitude, or attitude without velocity, means the sample is skipped. |
  | `HighVarianceSampleNeverInitialises` | A 15 cm σ sample is rejected. |
  | `DriftReinitOnlyAboveTheCommitHeight` | At 2.87 m: 20 innovation rejects, then a reinit. At 0.30 m: 25 rejects and no reinit. |
  | `BearingBeforeAny6dofUsesTheFallbackHeight` | Hand-derived intersection (3.29501, 4.00609, 10.0). |
  | `BearingUsesThe6dofPadAltitudeAndHeadingOnceSeen` | After an engagement reset, a bearing alone gives the exact pad centre (3, 4, 9.7). |
  | `BearingsAreDecimated` | 380 bearings → 24 fused. |
  | `BearingsStayFreshWhileTrackingSoTrackFallsBackToHoming` | 6DOF stops, bearings continue → HOMING, not RECOVER. |
  | `TickExtrapolatesTheEstimateWithoutAdvancingTheFilter` | `tick()` leaves the filter at its own time. |
  | `HoldFollowsTheDroneUntilOffboardThenLatchesWithYaw` | The hold tracks the drone outside Offboard, then latches with the yaw. |
  | `HoldRelatchesWhenVelocityControlEnds` | TRACK → RECOVER → EXIT: the hold is where the drone is at EXIT, and the next tick sends PX4 Hold. |
  | `EngagementDiscardsAStaleEstimateButKeepsAFreshOne` | A 2 s old estimate is dropped at engagement; a 53 ms old one is kept. |
  | `VelocityResetCounterInflatesPadVelocityVariance` | P(3,3) grows by 0.09, once. |
  | `NonFinitePixhawkDataIsIgnored` | NaN PX4 messages leave everything finite. |
  | `DisarmIsRepeatedAtMostEveryCommandRepeatS` | COMMIT → TOUCHDOWN: 4 DISARMs in 2 s, not 100. |

- **The first GREEN run had 6 failures, all from my test data**, not the controller:
  - I fed PX4 data seconds ahead of the pose, and the 2 s buffer had already evicted the samples at the pose's stamp.
  - A static pad gave **bit-identical** 6DOF samples, which the gate rightly rejects as frozen. The real sensor always has jitter.
  - One test left a 0.21 s gap between samples, which makes the gate settle for 20 samples.

  I fixed the tests: PX4 data now arrives interleaved in time, and the samples carry ~0.2 mm of jitter. No production code changed.
- **Mutation check.** Three behaviours broken on purpose; the original was restored byte-identical.

  | Mutation | Caught by |
  |---|---|
  | `tick()` advances the filter (`predict(now)`) | `TickExtrapolatesTheEstimateWithoutAdvancingTheFilter` |
  | Bearings ignored while 6DOF is trusted | `BearingsStayFreshWhileTrackingSoTrackFallsBackToHoming` |
  | Reinit allowed at any height | `DriftReinitOnlyAboveTheCommitHeight` |

- **Suites:** `landing_offboard` 22/22 (20 gtests), `kipa_sim` 53/53, `landing_core` 77/77; **0 compiler warnings**.

### 4. `landing.yaml`

- Every gate, estimator and FSM value from the plan's Global Constraints, under `landing_offboard_node`. That includes the sima additions `sigma_pos_rel_per_m: 0.03`, `descent_fresh_s: 0.06` and `track_descent_vrel_max_m_s: 0.3`, plus the wrapper's own parameters.
- **Checked live.** The node logs the key values at start-up: `gate sigma_pos max(0.050 m, 0.030*d)`. A misspelt key would have shown the default 0.000 there.
- **Not yet in the file:** the `fake_kipa_node` section. Task 11 adds it.

### 5. SITL results (Task 10 Step 3)

The runs used `tools/sitl_headless/session.sh` with `landing_offboard_node` and `pilot_offboard_landing.sh`. The pilot runs `commander takeoff` with `MIS_TAKEOFF_ALT=10`, then `commander mode offboard`. The drone was spawned 6 m E and 4 m N of the pad (7.2 m away).

| Run | `/landing/state` (sim s; sensor height) | Touchdown error (truth) | Engaged → disarmed |
|---|---|---|---|
| yaw 0, seed 1 | IDLE → SEARCH 47.76 (11.4 m) → HOMING 47.78 → TRACK 60.66 (5.19 m, 0.32 m off) → COMMIT 70.84 (0.37 m, 2 cm off) → TOUCHDOWN 75.48 → IDLE | **3.0 cm** ✅ (S1: < 10 cm) | 27 s |
| yaw 2.0 rad, seed 7 | same sequence: TRACK at 5.19 m, COMMIT at 0.38 m | **0.8 cm** ✅ | 25 s |

- **Estimate error against truth** (yaw-0 run, horizontal median):
  - HOMING above 5.5 m: 31.5 cm. That is 1668's 0.29 m offset, uncorrected until the pad heading is known. ✎ The vertical error was −18 cm in both runs, and not PX4's: its z was within 2 cm of truth. PX4's local z = 0 is the body's height at rest, 0.187 m above the pad top, and I had used 0 for the pad.
  - TRACK at 1–5.5 m: 11 cm. That is the fake's 6DOF bias, ~8 cm per axis at 5 m.
  - Below 1 m: **1.3 cm**.
- **The plan's Expected ("lands on the pad and disarms") holds.** One DISARM was enough; PX4 disarmed 20 ms later.

**"Switch QGC to Position mid-descent → IDLE, and the drone holds"** (`--leave-offboard-at TRACK`):
- `commander mode posctl` was **refused**: nav_state stayed 14. SITL has no RC, so there is no manual control for Position mode. This is verified, not assumed.
- The pilot then switched to Hold (`commander mode auto:loiter`): nav_state became 4, and the node logged `state -> IDLE (nav_state 4)`.
- PX4 then held 4.03 → 4.07 m for 15 s, armed.
- The real Position-mode path, with sticks or RC, is S5b in Task 12: manual, with the QGC virtual joystick.

### 6. Findings

1. **HOMING flies on a coarse estimate (~0.3 m), by design.** ✎ The first 6DOF sample is simply accepted: ~0.3 m off is inside the χ² gate at that range. Both landings logged 0 innovation rejects and 0 reinits, and TRACK followed the first sample by 12 ms. (I had written, without checking the counters, that the drift-reinit path did the handover.) 6DOF arrived at 5.19 m, not ~5.7 m, because the fake needs 3.0 s of continuous view to lock, as the real sensor does.
2. **PX4 v1.17 also publishes `/fmu/out/home_position_v1`** (suffixed). Not used: ✎ the controller takes the same value, the local z when PX4 arms on the ground (ruling 6).
3. **`Preflight Fail: height estimate not stable`** appears in PX4's log at boot. It is the same EKF height transient as Task 9 finding 1. ✎ I wrote that it "did not bite". It did: the first landing started 11.4 m up instead of 10 m, because PX4 set home with a −1.79 m error.

### 7. Rulings (Task 10)

1. **The glue logic is a ROS-free `LandingController` in `landing_offboard`, with 15 tests (✎ 30 after the review).** I kept it out of `landing_core` so that library's reviewed API stays unchanged. *Cost:* approach B (`landing_mode`) must reuse it, so move it into `landing_core` then.
2. **`landing.yaml` is created in Task 10, at its Task 11 path.** It has only the `landing_offboard_node` section. *Cost:* none.
3. **The filter is predicted before the gate**, so the Mahalanobis distance is evaluated at the sample's own time. The plan lists the gate first. *Cost:* none.
4. **`sensor_latency_s` = 3 ms (process.md §7)** is subtracted from every sensor stamp. *Cost:* the staleness check includes those 3 ms.
5. **Bearings are always gated, but fused only while 6DOF is not trusted** (the consistency check runs on a filter copy). They are decimated to 25 Hz, and `bearing_min_interval_s` must stay below `descent_fresh_s − latency`, or HOMING could never descend. The ray starts at the sensor and is cut at the beacon's depth, and 1668's offset is corrected once the heading is known. *Cost:* before 6DOF the estimate sits ~0.3 m off; ✎ the first 6DOF samples pull it in.
6. ~~**`pad_altitude_fallback_m` = 0 means the EKF origin**, used until 6DOF is seen, not PX4's home position.~~ ✎ **Reversed by the final review (#3):** the spec says home altitude. It is now the default (`pad_altitude_from_home`), and only the sim's `landing.yaml` uses the EKF origin, because SITL sets home with an error of up to 1.9 m.
7. ~~**`bearing_fresh` = a bearing accepted within `bearing_lost_s`, as the plan says.**~~ ✎ **Reversed by the final review:** together with the FSM's own timer that doubled the spec's 0.5 s to ~1 s, and sent TRACK to HOMING instead of RECOVER when both signals were lost. It is now "accepted within `bearing_fresh_s`" (0.1 s).
8. **Hold and yaw latching as in section 2.** ✎ *Cost:* I wrote "none found". It was the review's critical finding: the hold stayed latched while disarmed in Offboard.
9. **On engagement a stale (or never-initialised) estimate is discarded and the gate reset.** The pad altitude and heading latches survive a re-engagement, ✎ but no longer a new flight: PX4's height datum can drift between flights. *Cost:* the moving pad (Task 13) needs its own altitude source.
10. **DISARM at most every 0.5 s.** ✎ `SetModeHold` too, until PX4 has left Offboard. *Cost:* none.
11. **No setpoints are streamed until a valid local position exists**, because there is nothing sensible to hold. The plan says "every tick, in every state". *Cost:* none; PX4 cannot be armed into Offboard without a local position anyway.
12. **`/landing/state` is transient-local and published once at start-up; `/landing/pad_rel` is NaN while the estimate is invalid; stats are logged every 2 s.** *Cost:* none.
13. **Headless Step 3:**
    - `px4-commander takeoff` and `mode offboard` stand in for QGC.
    - The mode-loss check uses Hold, because Position mode is refused without RC (verified).

    *Cost:* the RC/stick override path waits for S5b.

---

## Final review of Tasks 9–10 and the fixes (2026-12-22)

You switched the model to Opus 5.6 and asked me to continue, and to supersede anything that
looks abnormal. So this session did two things: the fresh-context review that session 2 still
owed, and an audit of my own session 2 claims against the recorded flights.

**How the review ran.** A `general-purpose` agent on Opus, read-only, with the plan's Review
Focus and every ruling above. (Session 2's `feature-dev:code-reviewer` had no shell, and was
stopped before it reported.) It did not just read: it compiled the controller and the fake
into its own closed-loop harness, ran PX4's position-control sources, and re-read my bags.
Verdict: *ready with fixes*: 1 critical, 2 important, 9 minor findings, and 4 rulings it
disagreed with. I checked each claim against the code, the PX4 v1.17 source and the bags
before changing anything. Every finding held up. One supporting number did not: PX4's velocity messages are 20 ms apart, not 24 ms.

### What was wrong, and what I did

Every fix has a test that I watched fail for the stated reason first.

| # | Problem | Fix | Test (RED → GREEN) |
|---|---|---|---|
| **1 critical** | **Arming could send the drone off to where it last landed.** PX4 stays in Offboard after a landing disarms it. The controller kept its hold position latched while in Offboard, armed or not. Carry the drone away, arm it, and it flies back. | The hold follows the drone unless PX4 is armed **and** in Offboard. | `ArmingInOffboardHoldsWhereTheDroneIsNotWhereItLastLanded`, and in SITL (below) |
| **2** | **A clock that jumps back made old data look new.** Restart the sim world with the node left running, and the ages against the old session are negative, i.e. "fresh". The node would descend blind to the ground from 10 m, and drop all new PX4 data. | A jump back of more than 0.1 s discards everything learned so far. The fake sensor also restarts its model and fault schedule. | `ClockGoingBackwardsStartsOver`, `FakeKipa.WorldResetRestartsTheSensorAndTheFaultSchedule` |
| **3** | **Wrong height reference before 6DOF.** The spec says home altitude; I had used PX4's local origin. If the EKF height drifts +0.8 m between boot and take-off, the drone never gets low enough to see the pad. The 6DOF pad altitude also survived into the next flight. | Home altitude (local z when PX4 arms on the ground) is the default; without it, bearings are refused. Arming forgets the last flight's pad altitude. The **sim** keeps the local origin, see "Your attention". | `BearingBeforeAny6dofUsesTheHomeAltitude`, `BearingIsRejectedWhileThePadAltitudeIsUnknown`, `ArmingForgetsThePadAltitudeOfThePreviousFlight` |
| 4 | **TOUCHDOWN streamed a position hold.** PX4 reads a hold even slightly above the drone as a take-off request, clears `landed`, and then refuses every disarm. | Keep descending at 0.35 m/s until disarmed. | `DisarmIsRepeatedAtMostEveryCommandRepeatS` |
| **5** (raised from minor) | **Blind flight was extrapolated with the latest velocity × the whole gap.** process.md §7 defines an integral. The same shortcut in the filter's prediction invents a moving pad after a sensor gap: −1.23 m/s in the test, which the controller then follows. | Every PX4 velocity is integrated into a displacement, used for both. | `BlindExtrapolationIntegratesTheVelocityHistory`, `SampleAfterAGapDoesNotInventAPadVelocity` |
| 6 | If PX4's position was invalid on the exact tick velocity control ended, the old hold point stayed for good. | Command zero velocity until there is a valid position, then hold there. | `NoStaleHoldWhenThePositionIsInvalidAsVelocityControlEnds` |
| 7 | `SetModeHold` was sent once over a best-effort link. | Repeat every 0.5 s until PX4 has left Offboard. | `Px4HoldIsRequestedAgainUntilPx4LeavesOffboard` |
| 8 | A bearing that arrived before its PX4 data used up the 40 ms slot, so HOMING stopped descending now and then. | Take the slot only once the data is there. | `BearingThatArrivesBeforeItsPx4DataDoesNotUseUpTheSlot` |
| 9 | `fake_kipa.launch.py`'s defaults overrode `params_file`: Task 11's YAML would have been ignored silently. | Only arguments you type are passed on. | `test_fake_kipa_launch.py` (5 checks failed) |
| 10 | Fake sensor latencies above ~26 ms were silently clamped, which would have spoiled Task 13's latency sweep. | The history length follows the latency. | `FakeKipa.LatencyMayExceedAFewOdometrySamples` |
| 11 | A misspelt key in `landing.yaml` was ignored, and `ros2 param set` reported success without any effect. | Unknown keys stop the node with a clear message; parameters are read-only. | Old binary: started with `0.000*d`, "Set parameter successful". New: "unknown parameter(s) … sigma_pos_rel_perm", "read-only" |
| ruling 7 | `bearing_fresh` doubled the spec's 0.5 s, and losing both signals went through HOMING before climbing. | "Fresh" now means 0.1 s. | `HomingRecoversHalfASecondAfterTheLastBearing` (0.94 s before), `LosingBothSensorsGoesStraightToRecover` |

**Found by my own audit:**

| Problem | Fix | Evidence |
|---|---|---|
| **`session.sh` could delete your files.** It ran `rm -rf` on a path built from the run name. An empty name wiped all earlier runs; `../../x` deleted folder `x` of the repo. | Only plain names are accepted. | `tools/sitl_headless/test_session.sh`: 8 names fail → pass, on a throw-away copy |
| **EKF resets moved the hold.** The reviewer left this out as unmeasured. The bags show a heading reset in flight in all 4 runs (up to 1.85°). PX4 shifts only the last setpoint it received, and we send the old one again 20 ms later. | The latched hold, yaw and pad altitude move with the reset. | `EkfResetsMoveTheLatchedHoldAndYaw`, `EkfHeightResetMovesThePadAltitude` |
| **The pad height in HOMING was 0.187 m off in the sim.** PX4's local z = 0 is the body's height at rest, not the ground. | `pad_below_home_m: 0.187` | In SITL: the median vertical error in HOMING went from −24.9 cm to between −2.2 and −5.6 cm (4 flights) |
| **An empty value could be read** in the new displacement code: PX4 data stops for more than 2 s, and the clock then steps back by less than 0.1 s. Rare, but undefined behaviour. | The estimate is invalid until the history covers "now" again. | `NoEstimateWhenTheVelocityHistoryDoesNotReachBackToNow` (aborts → passes) |
| **My `--carry-and-rearm` pilot tested the wrong thing.** It returned 1 for the good flight too, because it waited for PX4's Land mode to disarm (see below). | It now measures how far the drone moved: limit 0.15 m. | On the two recorded logs: 0.46 m (old node) and 0.05 m (new node) |
| Several of my session 2 claims were wrong. | Corrected above, marked ✎. | |

### Flights after the fixes

All flights are headless SITL, from about 10 m up and 7.2 m to the side. `rearm_before` flies the node
**before** the fixes (commit `7531351`); the others fly the fixed one.

| Run | What it does | Touchdown error | Height error in HOMING (median) | Blind-phase position error (max) | Armed again after being carried |
|---|---|---|---|---|---|
| `rearm_before` (old node) | land, carry to world (3, 2), arm | 3.4 cm | −24.9 cm | 10.0 cm | **took off by itself:** 0.28 m up and 0.29 m sideways in 6 s, ended 4.9 m away |
| `rearm_after` | same | 1.0 cm | −2.7 cm | 1.6 cm | stayed: 0.00 m |
| `yaw_after` (drone yaw 2.0, seed 7) | land | 1.5 cm | −2.7 cm | 6.4 cm | – |
| `leave_after` | leave Offboard in TRACK | – | −5.6 cm | – | – |
| `final` (the committed code) | land, carry, arm | 2.9 cm | −2.2 cm | 2.4 cm | stayed: 0.00 m, pilot exit 0 |

- **Leaving Offboard still works.** In `leave_after` the node went to IDLE, and PX4 held 3.59 → 3.67 m for the next 15 s.
- **TOUCHDOWN now streams a descent** (0.35 m/s down) in every landing, and PX4 disarmed on the first request.
- **Do not read the touchdown column as an improvement.** All of them are inside the 10 cm limit, and one flight each is too few to compare. The fair comparison for the blind phase is the same flight computed both ways: in `rearm_before`, the old shortcut gives up to 10.0 cm and the integral 5.7 cm.
- **What is left of the blind error is mostly PX4's.** In `yaw_after`, 3.9 of the 6.4 cm come from PX4's own velocity error over 4 s. The rest is the small pad velocity the filter estimates, times those 4 s.
- **`rearm_after` shows "pilot exit code 1", and that is not our node.** After the test the pilot asked PX4 to land a drone that already stood on the ground. PX4's land detector wants steady low throttle, never got it in 33 s, and did not disarm. Our node was IDLE by then, and the old one shows the same.
- **Limit of this test:** the drone was watched for 6 s. PX4 stops counting an Offboard-armed drone as landed after about 2 s and raises the throttle, even though it stays put. So on hardware do not arm in Offboard: take off first, then switch.

**Test suites on the final code** (`colcon test` + `colcon test-result`): `landing_offboard` 37/37 (30 controller and 5 px4_io tests, plus one entry per test program), `kipa_sim` 57/57, `landing_core` 77/77, 0 warnings; `test_session.sh` OK. The PX4 tree is untouched: `parameters.bson` and `dataman` have the same checksums as before Task 9.

### Your attention

1. **`pad_altitude_from_home: false` is for the sim only.** SITL sets home with an error of 0.2–1.9 m, so the spec's rule cannot work there. On hardware, leave it at its default (`true`) and measure `pad_below_home_m` (body height at rest minus pad-top height). The consequence is that the sim does not exercise the hardware path; only unit tests do.
2. **For Task 12, S3 as written will probably fail.** In the reviewer's harness, a fault injected at 3.0 m costs 0.25–0.32 m of altitude, against S3's limit of 0.10 m: 60 ms until the descent stops, plus braking from 0.8 m/s. Either lower `track_descent_max_m_s` or revisit the limit. ✎ Settled the same day with real SITL flights (0.15–0.19 m, not 0.25–0.32 m), see the next section.
3. **For Task 12, S4:** a gust during COMMIT is flown blind and without an abort, as the spec says. The reviewer's crude wind model missed the pad by 0.7–1.2 m at 8 N. Only S4 will tell.
4. **Something to look at with the team:** PX4 takes about 3.7 s on the pad to report `landed`. Until then the node keeps pushing down. That is fine on a static pad, less so on a moving one.

---

## S3 pass rule, from three fault flights (2026-12-22)

You asked what I would suggest for S3, then told me to write it into the plan. This changes
documents only: no code and no tuning value.

**Decision:** keep the 0.8 m/s TRACK descent, and replace S3's single limit (0.10 m of altitude
lost during a fault) with a reaction-time check plus altitude limits that tighten towards the
pad. **It loosens a pass criterion, so the team should sign it off.**

### The flights

Three headless SITL landings from about 10 m, with faults injected on the way down, using the
code of commit `30dc25e`:

| Run | Seed | `fault_schedule` | Descent cap |
|---|---|---|---|
| `s3_a` | 11 | `3.0 1 0 1.0 2 0.5 0.4 1 0` | 0.8 m/s |
| `s3_b` | 12 | `3.0 2 0.5 1.0 1 0 0.4 2 0.5` | 0.8 m/s |
| `s3_a_slow` | 11 | as `s3_a` | 0.5 m/s (`-p track_descent_max_m_s:=0.5`) |

Kind 1 is DEGRADE: σ ramps up over 0.3 s, then the position freezes, then nothing. Kind 2 is
DROPOUT: no pose for 0.5 s. To repeat one, use the landing recipe in
[`tools/sitl_headless/README.md`](../../tools/sitl_headless/README.md), add `seed:=…` and
`fault_schedule:="…"`, and add `/kipa_sim/fault_active` to `BAG_TOPICS`.

| Run | Fault | At | Sinking at | Descent command ended after | Altitude lost |
|---|---|---|---|---|---|
| `s3_a` | DEGRADE | 2.99 m | 0.81 m/s | 104 ms | **18.5 cm** |
| `s3_b` | DROPOUT | 3.00 m | 0.81 m/s | 64 ms | **15.0 cm** |
| `s3_b` | DEGRADE (spontaneous) | 2.07 m | 0.82 m/s | 88 ms | 17.1 cm |
| `s3_a` | DROPOUT | 1.00 m | 0.32 m/s | 64 ms | 5.4 cm |
| `s3_b` | DEGRADE | 1.00 m | 0.37 m/s | 92 ms | 8.5 cm |
| `s3_a` | DEGRADE | 0.40 m | 0.10 m/s | 84 ms | 2.1 cm |
| `s3_b` | DROPOUT | 0.40 m | 0.10 m/s | 64 ms | 2.0 cm |
| `s3_a_slow` | DEGRADE | 3.00 m | 0.50 m/s | 76 ms | 9.7 cm |
| `s3_a_slow` | DROPOUT | 1.00 m | 0.36 m/s | 72 ms | 6.3 cm |
| `s3_a_slow` | DEGRADE | 0.40 m | 0.10 m/s | 80 ms | 0.9 cm (COMMIT after 0.10 s) |

- The node never commanded a descent again during a fault (0 setpoints in all ten).
- All three landed: 0.7, 6.3 and 0.7 cm from the pad centre.

### What it means

1. **The controller does what the spec asks; the old limit left no room for physics.** Of the 15 cm lost to the DROPOUT at 3 m, about 5 cm go by before the command stops, and about 10 cm are PX4 braking. Earlier flights without faults agree: when the cone gate stopped a 0.8 m/s descent, the drone sank another 9.5–10.5 cm.
2. **These flights did not hit the worst case.** A DEGRADE is noticed when its σ crosses the gate (9 cm at 3 m). With the model's lowest σ peak (15 cm) that takes ~0.13 s, plus 60 ms of freshness and one 20 ms tick: ~0.21 s. **Estimated** worst case: ~27 cm lost at 3 m, ~10 cm at 1 m, ~3 cm at 0.4 m. The new limits (0.30, 0.15, 0.05 m) sit just above these.
3. **Flying slower is the expensive way out.** The same estimate gives ~16 cm at 0.5 m/s, so the 9.7 cm above was luck. Staying under 10 cm needs ~0.3 m/s, about 8 s more per landing.
4. **The reviewer's harness was pessimistic** (0.25–0.32 m in every run), but its conclusion was right: S3 could not pass as written.
5. **A DEGRADE at 0.4 m can end in COMMIT.** In `s3_a_slow` the node committed 0.10 s after the fault began. COMMIT needs an estimate younger than 60 ms, so the gate was still accepting samples early in the ramp. The landing was good (0.7 cm). S3's outcome check covers this case, not the fault interval, which ends at COMMIT.

### What changed in the plan (Task 12)

- **S3 pass row and a new "S3 limits" table:** reaction ≤ 0.10 s (DROPOUT) or ≤ 0.25 s (DEGRADE), no new descent, and the altitude limits above.
- **`landing_monitor.py`:** `max_descent_while_fault_m` is replaced by one record per fault. An interval starts only when `fault_active` turns true in TRACK. Otherwise the normal HOMING descent, with the pad still out of 6DOF range, counts as a fault (Task 9, finding 3).
- **A missing fault is not a pass:** a run that lands must have one record per scheduled fault. Otherwise a fault that never fired would look like a success.
- **Seeds:** run i uses `seed + i`. With one fixed seed, all 20 runs would repeat the same faults (Task 9, finding 4).
- **S3 scenario:** spontaneous faults off (`degrade_rate_per_s: 0.0`), and the two schedules above in turn.
- **`process.md` is unchanged:** its S3 wording ("never descends on bad data; recovers or exits cleanly") is what the new rule tests.

**Check of the rule itself.** I ran it as worded in the plan on the three recordings. It picks out
the 10 faults, leaves out the other 5 times `fault_active` turned true, and all 10 are within the
limits. It also matched the spontaneous fault at 2.07 m to the 3.0 m entry, which is why S3 must
switch spontaneous faults off.

*Cost if I'm wrong:* the limits rest on one or two faults per case and an estimate. If the 20
runs come close to a limit, look at the bags before changing the number.

---

## Task 11 — `landing_bringup`: one-command sim launch (2026-12-22)

Your request: "start task 11, complete it". Base commit `59f1d98` (your `.gitignore` commit).

**Result:** three commands start the whole sim, and the drone lands on the pad. How to use it is in
[`ros2_ws/README.md`, "Run the landing sim"](../../ros2_ws/README.md#run-the-landing-sim).

### 1. What was built

| File | What it does |
|---|---|
| `landing_bringup/launch/sim.launch.py` | Starts the bridge and `fake_kipa_node` (by including `fake_kipa.launch.py`), `landing_offboard_node` and `MicroXRCEAgent udp4 -p 8888`, all on sim time. Arguments: the plan's four, plus `seed` and `params_file`. |
| `landing_bringup/config/landing.yaml` | New `fake_kipa_node` section: field of view, ranges, noise table, failures, geometry. |
| `landing_bringup/scripts/start_px4.sh` | PX4 attached to `x500_0`, with the sim params set **and checked**. Ctrl-C stops it cleanly. |
| `landing_bringup/{package.xml,CMakeLists.txt}`, `test/` | The package and its two tests. |
| `kipa_sim/launch/fake_kipa.launch.py` | Two fixes, see section 2. |
| `tools/sitl_headless/check_ekf_gaps.py` | Tells from a flight log whether the computer kept up, see section 5. |

### 2. Bugs found on the way

1. **Typed launch arguments would have been ignored silently.** `fake_kipa.launch.py` promises that an argument you type beats the `params_file`. That was only true while `landing.yaml` had no `fake_kipa_node` section. ROS keeps one entry per node *key* (`/**`, `fake_kipa_node`, …) in order of first appearance, and applies them in that order. `launch_ros` files both our defaults and the typed values under `/**`, which comes first, so the YAML's `fake_kipa_node` entry won. `pad_pose:="2 1 …"` would have left the simulated pad at (0, 0).
   - Measured with the real node, in nine orders. The old test assumed "later wins", so it could not see this.
   - Fix: typed values go into a params file of their own, under `/fake_kipa_node`.
   - `test_fake_kipa_launch.py` now models the real rule: 5 checks failed, then passed.
2. **A typo in `params_file:=` was only a warning.** ROS then runs both nodes on their built-in defaults. It is now an error (RED → GREEN).
3. **My own launch file left an agent behind when it refused an argument.** The agent was started first, and an aborted launch does not stop it, so port 8888 stayed taken. It now starts last (RED → GREEN).

### 3. Tests

| Test | What it checks |
|---|---|
| `test_sim_launch.py` (4 parts, 1.4 s) | Runs the real `ros2 launch` with the real nodes, and reads their parameters back over ROS. Every key of `landing.yaml` arrives. Typed arguments beat it. All nodes use sim time. The agent gets port 8888. Ctrl-C stops everything. A bad argument leaves nothing running. The YAML's sensor values equal the defaults that `FIDELITY.md` checked. |
| `test_start_px4.sh` (8 cases, 2 s) | Runs the script against a stand-in PX4: params, `NAV_DLL_ACT`, private folder, Ctrl-C, SIGTERM, a param that does not take, PX4 dying at boot, no world, PX4 not built. |

- Both use stand-ins for the agent, PX4 and `gz`, and a private ROS domain, so they do not disturb a running sim.
- **Do they catch mistakes?** I broke copies of the package in 13 ways, and 12 were caught. The 13th (not passing `seed` on explicitly) changes nothing, because launch hands it to the included file anyway.
- **All suites:** `landing_core` 77, `kipa_sim` 57, `landing_offboard` 37, `landing_bringup` 4: 175 tests, 0 failures, 0 build warnings. `test_env.sh` and `test_session.sh` OK. `landing_bringup`'s suite also passes in a shell that has not sourced our workspace.

### 4. Flights (plan Step 2)

All with the README's three commands. `pilot_offboard_landing.sh` stood in for the QGC clicks: take-off to 10 m, then Offboard.

| Run | Setup | States after HOMING | Touchdown error | Estimator gaps |
|---|---|---|---|---|
| `t11_gui` | `--gui` | TRACK → RECOVER ⇄ HOMING (3×) → TRACK → COMMIT → TOUCHDOWN | 0.9 cm | **31, up to 0.2 s**, see section 5 |
| `t11_moved_pad` | pad at (2, 1), yaw 0.5, `pad_pose:=` typed, seed 7 | TRACK → COMMIT → TOUCHDOWN | 2.2 cm from the **moved** pad | 2 |
| `t11_gui2` | `--gui`, nothing else running | TRACK → COMMIT → TOUCHDOWN | 1.2 cm | 0 |
| `t11_final` | the committed code, `--headless` | TRACK → COMMIT → TOUCHDOWN | 1.6 cm | 0 |

- From Offboard to disarmed: 25–26 s in the three normal landings.
- Every process stopped on Ctrl-C, and nothing was left running.
- **The PX4 tree is untouched:** `parameters.bson` and `dataman` have the same checksums as before.
- **Not tested: QGC itself.** The take-off and Offboard clicks were PX4's command-line client. Please do the first run with QGC yourself.

### 5. Finding: an overloaded computer looks like a controller bug

In `t11_gui` the drone sank at up to 1.25 m/s while PX4 believed 0.8 m/s, reached the pad without COMMIT, and bounced between RECOVER and HOMING before it landed.

- **Not our node.** PX4's log shows its commanded speed, and PX4 believed it was following it (within 0.05 m/s). But PX4's own vertical velocity was wrong by up to 0.65 m/s, while its accelerometer, barometer and GPS were right.
- **Cause.** PX4's estimator (EKF2) skipped IMU samples: 295 of about 350 cycles ran in the worst 3.5 s, with one hole of 0.18 s. The gaps started when I ran another container command next to the flight. For the 39 s before that, with the GUI open, there were none.
- **Check.** I flew the same thing again with nothing else running (`t11_gui2`): no gaps, a normal landing. All 15 earlier flight logs have no gaps either.
- **What to do:** do not build or run analysis while the sim flies. If a flight looks odd, run `check_ekf_gaps.py` on its log first.
- **A side result:** the FSM handled it. It climbed, found the pad again and landed 0.9 cm from the centre.

### 6. Rulings (Task 11)

1. **`start_px4.sh` runs `px4 -d -w <private folder>`, not `sleep infinity | make …` with a param reset on exit.**
   - PX4's `rcS` applies every `PX4_PARAM_*` with `param set`, which is saved (seen in the private `parameters.bson`). So with `make`, four more params would stay in your PX4 tree, not only `NAV_DLL_ACT`. One of them is `COM_RCL_EXCEPT=4`, which ignores RC loss in Offboard.
   - Ctrl-C reaches PX4 at the same moment as the script, so a reset on exit would come too late.
   - *Cost:* PX4 is not rebuilt automatically, and params changed in QGC last only until PX4 stops. Each start uses 15–20 MB in `sim_runs/px4/`.
2. **Every `PX4_PARAM_*` is checked after boot**, and set again if it did not take. The plan asks for this only for `NAV_DLL_ACT`. *Cost:* none.
3. **The script refuses to start without our Gazebo world** (it waits 30 s). PX4 would otherwise start a Gazebo of its own, without pad or drone. *Cost:* none.
4. **`--headless` sets `HEADLESS=1` as the plan says, but it has no effect here.** PX4 reads it only when it starts Gazebo itself. *Cost:* none.
5. **Two more launch arguments than the plan: `seed` and `params_file`.** Task 12 needs both. *Cost:* none.
6. **The `fake_kipa_node` section repeats all sensor-model defaults, and a test compares them.** Otherwise, updating the C++ defaults after the outdoor tests (as the plan says) would do nothing in the sim. *Cost:* change both places, or the test fails.
7. **`pad_pose`, `pad_moving`, `csv_dir`, `fault_schedule` and `seed` are not in the YAML.** They belong to a single run. *Cost:* none.
8. **Plan text synced afterwards, at your request:** the params note, startup order, stdin note, Task 11, how Task 12 passes `px4_params` and `sensor_overrides`, and the outdoor-data note. No threshold or pass criterion changed.

### 7. For Task 12

- **`px4_params`:** pass them to `start_px4.sh` as `PX4_PARAM_*`. It already handles values equal to a firmware default, and stops if one does not take.
- **`sensor_overrides`:** write a full copy of `landing.yaml` with the changes and pass `params_file:=`. A file with only the fake's section would leave the landing node on its built-in defaults.
- **One PX4 folder per run:** set `PX4_RUN_DIR`.
- **Stopping:** SIGINT or SIGTERM to `start_px4.sh` stops PX4. From a bash script use SIGTERM, because background jobs ignore SIGINT.
- **Run `check_ekf_gaps.py` on every run's log**, and count a run with gaps as invalid, not as failed. Do not run scenarios in parallel.

---

## The pad model now looks like the real pad (2026-12-22)

Your request, with a photo: "can you model the beacon to look more like this? add wheels are the bottom".

**Before:** a dark 1 × 1 m box with red discs. **Now:** the white board with its 5 cm grid and lettering,
the black controller box with the big LED (1668), six small LEDs in black housings, and four caster
wheels. The cables run **under** the board. (The cables on top and the yellow tape in the photo were a
temporary arrangement; my first version copied them, and you had them removed.)

- **How:** `kipa_sim/scripts/make_pad_model.py` generates `models/kipa_pad` (SDF, three meshes, one texture) from `beacons.yaml` and the sizes read off the photo. Change the script, not the SDF.
- **The photo confirms the beacon map.** I fitted it to the six small LEDs at their map positions: they agree within 2.4 mm. The box with 1668 comes out at (0.004, 0.299), and the map says (0, 0.29).
- **⚠ The board is 0.75 × 0.75 m, not 1 × 1 m** as process.md §10 and the plan assume. You confirmed the scale: every square is 5 × 5 cm, and the free field in the middle 20 × 20 cm. In the flattened photo the lines are 4.9–5.1 cm apart, and there are 14 squares (70 cm) plus a border of about 2.5 cm on each side. The model uses 0.75 m, for the look and for the collision box.
- **Beacon positions are unchanged**, so the simulated sensor sees what it saw before.

**The wheels raise the board.** Its top is now 0.15 m above the ground (it was 0.04 m). I chose the wheel size (8 cm), their place (25 cm from the centre lines, clear of the corner LEDs' cables) and this height, because the photo does not show them.

| Changed with it | From | To |
|---|---|---|
| Default `PAD_POSE` (`start_world.sh`) and `pad_pose` (`fake_kipa_node`) | z = 0.04 | z = 0.15 |
| `pad_below_home_m` in `landing.yaml` (0.227 m − pad height) | 0.187 | 0.077 |
| `check_landing.py`, `check_step2.py` | 0.04 fixed | `PAD_Z` argument, default 0.15. Give 0.04 for older recordings. |

**Rulings**
1. **Only the board collides.** Box, cables, housings and wheels are visual. *Cost:* the sim does not show a skid touching the box.
2. **The LEDs glow so that you can see them.** The real ones are infrared. *Cost:* none; the simulated sensor uses geometry, not the picture.
3. **`process.md` is unchanged** (the team's spec).
4. **Task 12's "on pad" limit is now 0.18 m instead of 0.40 m, at your request, pending team sign-off.** 0.40 m is past the edge of the board (0.375 m). The skid corners reach 0.187 m from the drone's centre, so below 0.188 m they are on the board at any yaw. *Cost:* stricter, but all landings without injected faults so far were within 3.5 cm (with faults: 6.3 cm at worst). S1's 0.10 m limit is unchanged.

**Tests:** `test_world_assets.py` now also checks the board size (box and mesh), that every mesh and texture exists, that the cables are under the board, and that the wheels stand on the ground at the default pose. `test_sim_launch.py` checks that the three places holding the pad height agree. All 175 tests pass.

**Flight on the new pad** (`wheels_pad`, headless, nothing else running; flown before the cables and tape were removed, which are visual only): SEARCH → HOMING → TRACK →
COMMIT → TOUCHDOWN → IDLE, 0.8 cm from the centre, no estimator gaps. The drone came to rest with its
body 0.377 m above the ground, which is 0.15 + 0.227 m.

**First landing with QGC** (by you, 14:15, still on the old pad): 2.8 cm from the centre, no estimator
gaps in the last 40 s. Before it, the node had given up five times (SEARCH → EXIT), because the drone
hovered at about 42 m. Beacon 1668 reaches 16.9 m in the sim. The README now lists this.

---

# Session 5 (2026-12-22) — Task 12

## Task 12 — automated scenarios S1–S5c and evaluator

Your request: "complete task 12". Base commit `bc22c23`.

**Result:** all six automatic scenarios pass, 20 flights each: 120 of 120, none repeated. S5b (by hand) is still open. S4 passes only with a new behaviour that needs your sign-off. How to use it:
[`ros2_ws/README.md`, "Automatic landing scenarios"](../../ros2_ws/README.md#automatic-landing-scenarios).
Results: [`sim_runs/README.md`](../../sim_runs/README.md).

### 1. Your attention

1. **New behaviour, needs the team's sign-off: COMMIT can climb back.** process.md §8 says there is no abort in COMMIT. With that rule S4 cannot pass: the drone crashed (section 4). It now goes to RECOVER when it is more than 10 cm off the pad centre and still at least 5 cm above touch-down. Losing the sensor alone still never aborts. The C++ default is off (= §8); `landing.yaml` switches it on (`commit_abort_exy_m: 0.10`, 0 = off). process.md is unchanged.
2. **S4 covers a gust at the start of COMMIT, not every gust.** The same 8 N starting 0.6 s later, or while the drone already stands on the pad, still blows it off the pad, and it crashes. PX4 keeps the motors running for about 3.6 s on the pad until it reports `landed`. The way out is a faster motor stop after contact, which is open item O2 in process.md. 8 N is a strong gust: it pushes this 2 kg drone sideways at 4 m/s².
3. **S5b (RC loss, stick override) is not done.** It needs QGC and a person. The steps are in the README, but nobody has tried them yet.
4. **The S3 limits and the 18 cm on-pad rule are still pending sign-off.** The 20 flights confirm the limits. The closest was 4.5 cm lost at 0.4 m (limit 5 cm), of which only 2.8 cm belong to the reaction (section 5).
5. **Two files had been saved from old editor tabs.** At 14:49 the plan and `ros2_ws/README.md` were overwritten with old versions by a Markdown formatter. Apart from formatting they equalled commits `7531351` and `1880825`, so they would have undone the S3 limits, the 18 cm rule and the Task 11 text. At your request I restored the committed versions; nothing of yours was lost.

### 2. What was built

| File (`landing_bringup/`) | What it does |
|---|---|
| `scripts/run_scenario.py` | Flies a scenario N times. Per run: world, PX4, launch, rosbag, monitor, pilot; then gusts or the kill; then stops everything. |
| `scripts/test_pilot.py` | Waits for PX4, arms, takes off, switches to Offboard. Repeats a command that PX4 refuses. |
| `scripts/landing_monitor.py` | Watches one landing against Gazebo's true positions and writes `result.json`. It judges nothing. |
| `scripts/summarize.py` | Compares the results with the pass rule and prints the verdict and a table. |
| `config/scenarios/*.yaml` | The six scenarios, each with its pass rule. A test compares them with the plan. |
| `landing_core` FSM, `landing.yaml` | The climb out of COMMIT. |

### 3. Tests

- **276 tests, 0 failures:** `landing_core` 82, `landing_offboard` 37, `kipa_sim` 57, `landing_bringup` 100; `test_env.sh` and `test_session.sh` OK.
- The logic of the monitor, pilot, summarizer and runner is ROS-free, so it is tested in 2 s without a simulator, on made-up flights.
- **Do the tests catch mistakes?** I broke copies of the scripts in 25 ways. 23 were caught; for the other two I improved the tests, and now they are caught, too.
- **A gap my own review found:** S5 would have counted a landing node that crashes by itself as a pass. Now it is a failure (RED → GREEN, after the batch). The verdicts of the 120 flights, computed again with it, are the same, and one more S5 flight with the final runner passed.
- **A bug the tests found:** the monitor took the height at which the node died 0.16 s too late.
- **Is the monitor right?** On the first flight it agreed with the independent `check_landing.py` on the height and distance at every state change.

### 4. S4: why it crashed, and the fix

First S4 flight, gust at the start of COMMIT (seed 400):

| After the gust starts | Off the centre | Sensor height | What the controller does |
|---|---|---|---|
| 0.3 s | 0.15 m | 0.30 m | keeps descending at 0.35 m/s |
| 0.5 s | 0.39 m | 0.25 m | keeps descending |
| 1.3 s | 1.46 m | 0.05 m | is beside the pad, tilted by 28° |
| 2.7 s | 1.6 m | – | flips: on the ground, but still steering back to the pad |

- **PX4 cannot hold against it.** It needs time to tilt, and by then the drone is off the pad. No value in `landing.yaml` changes that.
- **The controller knew.** At 0.5 s its position estimate was within 4 cm of the truth, with the drone 39 cm off. It just did not use it, because COMMIT descends at a fixed rate.
- **The spec contradicts itself here:** §8 "no abort", §10 S4 "cone gate holds altitude; still on the pad".
- **Fix:** COMMIT → RECOVER (climb, find the pad again, land again). With the same seed the drone climbs from 0.30 m and lands 3.5 cm from the centre.
- **It does not fire without need:** 20 climbs in the 20 S4 flights, none in the other 100.
- **Why it stops 5 cm above touch-down:** in COMMIT the blind estimate drifts, by up to 9 cm sideways and 7 cm in height (first 10 S1 flights). A climb then would be an unwanted take-off. Once the sensor has been below 0.15 m, the climb is off for the rest of that COMMIT.
- Tests: `Fsm.Commit*` (5 new; the 2 that ask for a climb were RED before the fix, the other 3 say when it must not climb). The plan's `CommitHasNoAbortOnSensorLoss` is unchanged.

### 5. Results of the full batch

The table is in [`sim_runs/README.md`](../../sim_runs/README.md), with what the results do *not* show. Raw data on this computer: `sim_runs/t12/full/` (3.5 GB, can be deleted).

Behind the numbers:

- **S3, 4.5 cm lost at 0.4 m (run 6):** the reaction cost 2.8 cm. The rest is slow drift: with the command "no vertical speed", the drone sinks at about 0.5 cm/s for the 3.5 s until the sensor is back.
- **S3, 10.0 cm touchdown error (run 9), the widest landing:** after the DROPOUT at 0.4 m the estimate was 9 cm off for a moment. The drone corrected, and entered COMMIT 1 cm off the centre but moving at 10 cm/s, just inside the limit (`commit_vrel_m_s: 0.10`). It then drifted for the 0.75 s to the pad. If S3 landings should be tighter, that limit is the one to lower.
- **S5, height lost before Hold:** up to 1.07 m in HOMING and 0.79 m in TRACK. PX4 follows the last command for `COM_OF_LOSS_T` (0.5 s), then brakes. Below 0.6 m it was 8 cm at most, because the descent is slow there.
- **The computer kept up in all flights:** the longest estimator gap was 24 ms (30 ms would make a run invalid).
- **PX4 tree untouched:** `parameters.bson` and `dataman` have the same checksums as before.

### 6. Rulings (Task 12)

1. **I followed the committed plan (`bc22c23`), not the version in your working copy.** *Cost:* none, see "Your attention" 5.
2. **COMMIT may climb out when blown off the pad.** *Cost if wrong:* a needless climb and a second approach; or the team keeps "no abort", and then S4 needs a weaker gust.
3. **`kill_node_at_s` counts from Offboard, and S5 draws from 1–24 s.** The plan says 10–40 s, but not from when. A landing lasts about 25 s after Offboard, so later kills would test nothing. *Cost:* none.
4. **A gust names the state it belongs to.** "During COMMIT" cannot be hit with a fixed time. *Cost:* none.
5. **Gusts are sent from Python, not with `gz topic`.** I tried the plan's command: it works, but takes 0.9 s to start, longer than the 0.75 s from COMMIT to the pad. *Cost:* none.
6. **Some runs are invalid and are flown again,** with the same setup and a new seed: PX4 missed sensor samples, Offboard was never engaged, or a planned fault, gust or kill did not happen. This is decided without looking at whether the run passed, and the summary lists every one. *Cost:* extra flights.
7. **One more outcome, `offboard_lost`,** for S5, and more fields in `result.json` than the plan lists. *Cost:* none.
8. **"No crash" means** never tilted beyond 60° and never touched down faster than 1 m/s. The plan does not define it. A crash fails every scenario, not only S5. *Cost:* a crash that does neither would be missed.
9. **A fault that ends in COMMIT before the reaction limit has passed is not a late reaction.** The S3 rule did not cover this case. *Cost:* none; the outcome check covers the landing.
10. **The pilot switches to Offboard 0.5 m below the take-off altitude, while still climbing,** as the plan says. It goes by PX4's height, which is still settling then: the true start was 7.8–9.4 m instead of about 9.5 m in S1, and 9.7–11.5 m in S2. *Cost:* S2 starts a little inside the edge of the envelope.
11. **The plan's text is unchanged.** Rulings 3, 4, 7 and 8 differ from its wording. *Cost:* until it is synced, read it together with this list.
12. **The final review is a self-review.** Claude Code allows subagents only if you ask for them. *Cost:* weaker than a fresh pair of eyes.

---

## The `gec_goa` world: the real field on the ground (2026-12-23)

Asked for: the area shown in QGC as the Gazebo ground, instead of plain grey. First with trees, buildings and
elevation, then reduced to "just put the image on the ground to scale".

**What was built**

| File | What it does |
|---|---|
| `kipa_sim/worlds/gec_goa.sdf.in` | `kipa_landing` with the photo on the ground (1180 × 1180 m, north up, centred on home) and a sky. Physics, pad, drone and GPS origin are the same. |
| `kipa_sim/scripts/make_ground_photo.py` | Builds the photo (0.29 m per pixel, 2.9 MB) from the zoom-19 tiles in QGC's map cache. It only reads the cache. |
| `kipa_sim/test/test_world_assets.py` | Three new checks: `gec_goa` differs from `kipa_landing` only in its looks, and the photo's size and centre match the script. |

How to use it: "Options" in [`ros2_ws/README.md`](../../ros2_ws/README.md). In a scenario file: `world: gec_goa`.

**Checks**

- **Scale and orientation:** rendered from 600 m up, with markers at the GPS corners of the geofence in `gecgoatest1.plan`. They lie on the same spots as in QGC's map. The tree south-west of home is 73 m away in both.
- **Tests:** `kipa_sim` 57 tests, 0 failures. With a changed physics step in `gec_goa`, the new check fails, as it should.
- **Flight:** one S1 landing in `gec_goa` with the Gazebo window open: `landed_on_pad`, 1.1 cm, longest estimator gap 16 ms. One flight shows that the world works; it is not a new S1 result.

**Rulings**

1. **The photo is git-ignored** (`models/gec_goa_ground/`). It is Bing imagery, and this repo is public. *Cost:* everyone runs the script once, and needs the area in their own QGC cache.
2. **A separate world.** `kipa_landing` and the scenarios are unchanged, so the Task 12 results still hold. *Cost:* two world files; the test keeps them in step.
3. **Everything is flat.** Trees and buildings are only in the photo, and nothing but the ground collides. Close to the ground the photo is blurred, because one pixel is 0.29 m. *Cost:* looks only.

---

## GPS approach (plan of 2026-12-23), Tasks 1–7

Plan: [`2026-12-23-gps-approach.md`](../superpowers/plans/2026-12-23-gps-approach.md). Design:
[`2026-12-23-gps-approach-design.md`](../superpowers/specs/2026-12-23-gps-approach-design.md).

**Decided by the user on 2026-12-23:** 10 runs per scenario before real hardware instead of 20 (`process.md` §10;
the six old scenario files now say `runs: 10`). The GPS scenarios S7a–e get 5, as an exception. One separate
reviewer agent checks all the GPS changes at the end.

### Task 1: PX4 does what the design assumes

`tools/sitl_headless/check_reposition.py` flies each assumption once, without our landing node.

| Check | Result |
|---|---|
| `fly_to` | PASS: 0.98 m from the target after 15.2 s, top speed 3.18 m/s, height change 0.00 m, always in Hold |
| `hold_does_not_stop` | PASS: still 2.93 m/s, 3 s after requesting Hold |
| `pause_stops` | PASS: 0.03 m/s after 4 s, 18.7 m short of the target |
| `geofence_is_silent` | PASS: command 192 acknowledged with result 0, moved 0.17 m |
| `offboard_from_hold` | PASS: Offboard after 0.03 s |
| `status_rate` | PASS: longest gap between two status messages 0.50 s |

The computer kept up (longest estimator cycle 16 ms). No deviations from the plan.

### Task 2: `ApproachManager` in `landing_core`

`approach.hpp` and `approach.cpp`: start checks, states, arrival, progress, and which command to send when. No ROS.
Without the header the build failed as expected; with it, `landing_core` has 99 tests, 0 failures, 16 of them in `test_approach`.

**Rulings**

1. **Disarming ends the approach without a command.** The plan does not mention it. PX4 can still say Hold after a
   disarm, and a target sent then would wait for the next flight. One extra test, `DisarmingEndsItSilently`.
   *Cost if wrong:* none, a disarmed drone cannot approach anything.
2. **An unknown pad altitude on the way stops the drone,** like bad GPS. *Cost:* none, it cannot normally happen in flight.

### Task 3: `LandingController` and the PX4 messages

`LandingController` feeds the `ApproachManager` and passes its commands on; `px4_io` builds the three new messages.
The new tests did not compile before the change. After it: `landing_offboard` 47 tests, `landing_core` 99, 0 failures.
The existing tests are unchanged: both test files only gained lines.

**Rulings**

1. **An approach that ends before the next tick is still reported.** With the plan's `approach_changed` alone, a start
   that is accepted and lost within 20 ms (the pilot takes over) would never have shown up on the topic. Extra test:
   `AnApproachThatEndsAtOnceIsStillReported`. *Cost if wrong:* one more message.
2. **After a clock reset the reason is "the clock was reset".** The plan only asks for the change to be reported. *Cost:* none.

### Task 4: the service, the state topic and the parameters

`/landing/start_approach`, `/landing/approach_state`, and 17 parameters in `landing.yaml` (the pad's position stays at
0, 0 there, so every start is refused until somebody sets it). The new part `approach` of `test_sim_launch.py` failed
before the change ("no such service") and passes now. All packages: 303 tests, 0 failures. No deviations from the plan;
the test also checks that the topic says `OFF` from the start.

### Task 5: the scenario tools

`test_pilot.py --approach`, `landing_monitor.py --watch-s`, the `approach:` key of `run_scenario.py`, and three new pass
rules in `summarize.py`. The new tests failed on the missing names first. Now 108 tests in the four files, 0 failures.

**Rulings**

1. **Without Offboard, a touchdown ends the watch, and the outcome is `no_offboard`.** In S7d, PX4 may already have
   landed the drone at home, and PX4 can change its mode when it disarms. The plan did not cover this.
   *Cost if wrong:* the last seconds after such a landing are not watched.
2. **S7d also fails if the landing node never ended the approach.** A node that has died sends no commands either, and
   would have passed. *Cost:* none.
3. **The pad's coordinates are worked out at height 0 of the WGS84 ellipsoid,** as the plan's test asks. The field is
   121 m higher, which changes 100 m by 2 mm. *Cost:* none.

The whole package has 116 tests, 0 failures.

### Task 6: scenarios S7a–e, first flights

The five scenario files, with the values of the plan's table. The two tests that describe them failed first.
`landing_bringup`: 126 tests, 0 failures. **These are single flights that show the scenarios work, not the S7 result:**
that is Task 7 (5 runs each).

| Scenario | Valid flights | Last valid flight |
|---|---|---|
| S7a from 60 m away | 3, all passed | on the pad, 3.2 cm from the centre (the others 1.7 and 2.1 cm) |
| S7b coordinates 5 m wrong | 2, both passed | on the pad, 1.2 cm (the other 3.5 cm) |
| S7c coordinates 30 m wrong | 3, all passed | gave up after its search, in Hold, never below 9.42 m |
| S7d Return selected on the way | 2, both passed | PX4 stayed in Return, no command from our node |
| S7e landing node killed on the way | 3, **1 failed**, see below | PX4 hovered 0.04 m from the pad's centre, never below 9.78 m |
| S1 normal landing, for comparison | 1, passed | 2.4 cm |

S7a's log shows what the plan asks for: one `FlyTo`, one change to `HANDOVER`, then SEARCH.

**S7e failed at first: lowest height 7.99 m, limit 8.5 m**

- **Cause:** the lowest point was the *start* of the approach. The drone never sank; it climbed from there to 10 m. When the
  take-off ended, PX4's height was still 1.9 m too high (the known SITL error), so the drone was only 8.0 m up. S7c has the
  same limit and could have failed the same way. The rule measured the take-off, not the approach.
- **First fix, discarded:** the test pilot waited for a steady hover (PX4's vertical speed below 0.1 m/s for 1 s). All five
  scenarios passed with it, but S7a had started at 8.64 m: the hover had looked steady for 3 s while the height was still
  1.8 m wrong. PX4's own data do not show it.
- **Fix:** `test_pilot.py --approach` waits until PX4's height agrees with the simulation's true height (0.3 m, for 1 s).
  Tried first on the recordings of 14 flights: every start would have been at 9.4–10.5 m. S7e, S7c and S7a were then flown
  with it (starts at 9.4–9.8 m). S7b and S7d have no height rule and were not flown again.
- The limits, the measurement and the flight code are unchanged.

**Rulings**

1. **The approach starts once PX4's height is right.** The plan starts it as soon as PX4 is in Hold. *Cost if wrong:* S7 no
   longer covers a start with the 2 m height error. Three valid flights had started with it (S7a at 8.64 m, S7d at 8.22 m,
   S7e at 7.98 m), and the drone did the right thing in all three.

**For Task 7: the computer was too busy in 6 of the 20 flights,** and those do not count. In Task 12 it was 0 of 120. During
the first batch the memory ran out (23 `kicad-cli` processes, 3.7 GB, not ours) and the system killed VS Code and the batch
with it. With 5 runs per scenario, `run_scenario.py` gives up after 8 attempts. Close other programs before the batch.

### Code review, before the batch (2026-12-23)

The one reviewer agent looked at all GPS changes **before** the 55 flights, not after them as planned: a fix in the flight
code afterwards would have made the flights worthless. It found nothing critical, 3 important and 5 minor points. I checked
its claims in PX4's source and in 16 recorded flights; they are right. Three of its minor points count as important here,
because of what they would do.

| Finding | Fix |
|---|---|
| **Pause and "Go to location" were overridden** within about the first second, after an ignored target, and in the last metre (there the drone would have *landed*) | The node reads PX4's current target (`/fmu/out/position_setpoint_triplet`). Once it is no longer ours, the approach ends silently. If that message is lost: a drone that has moved at all and then stops was stopped by somebody. |
| **Our commands could cancel a failsafe.** With the RC lost, PX4 says Hold for 5 s before it returns. A request for Offboard in that time would have cancelled the Return, and the drone would have landed without a pilot. | Hold with `failsafe` set does not count as Hold. |
| **S7d and S7e could pass without testing anything,** if the approach had ended by itself before the take-over or the kill | `result.json` has the end time (`approach.t_end`), and such a run fails. |
| **S7c did not check "ends in Hold",** which the spec asks for | `nav_state_end: 4`. The plan's table does not have it. All 5 earlier S7c flights ended in Hold. |
| **Our own failures were sorted out as invalid runs:** a crash before the planned event, or a landing node that died on the start command | Both count, and fail. |
| **A lost link could still send one Stop,** if the last message was a status | A "Hold" that is not clearly newer than the last position is not believed once the position is too old. |

13 of the 14 new tests failed before the fixes; the other one guards what already worked. All packages: 344 tests, 0 failures.

**Checked with the real PX4** (`tools/sitl_headless/check_approach_override.py`, new; S7 cannot show these cases):

| Check | Result |
|---|---|
| Pause 1 s after the start | PASS: noticed within 0.5 s, no command from our node in the 7 s after it |
| Failsafe on the way | PASS: noticed within 0.5 s, a new start is refused, PX4 returns after 5.0 s |
| Pause 0.8 m before the pad | PASS: noticed within 0.5 s, stays in Hold, does not land |
| A new start after that | PASS: hands over to Offboard |

It took three flights. In the first, my check asked for a drone standing still 7 s after the Pause, but PX4 overshoots
by about 4 m when it is paused while speeding up. The check now asks where PX4 is flying to. In the second, the drone never
left the ground: PX4 ran the motors at full power, but the commands did not reach Gazebo. Our node had sent nothing.

**One more fix, from the automatic security check of the commit:** if PX4 never reports its target at all, for example because
the firmware does not publish it, a Pause just before the pad would have gone unnoticed again. Now the approach then ends above
the pad, in Hold, and says "PX4 did not confirm our target". New test: `WithoutPx4sConfirmationItStaysInHold` (failed first).
In the older tests, the simulated PX4 now reports its target like the real one; what they expect is unchanged. What remains: one
lost message, exactly when somebody presses Pause within the last metre. **Changing the mode always works.**

**Rulings**

1. **The review came first,** see above. *Cost:* the reviewer has not seen Task 7's documentation; it reads that at the end.
2. **One more PX4 topic,** instead of only the "has moved" rule. *Cost if wrong:* an approach ends too early, with a message.
3. **Three minor points stay open.** If `px4-commander` hangs during a take-over, `run_scenario.py` stops with a traceback. And if
   6DOF locks during an approach and moves the pad's height by more than 1 m, the approach ends with "stopped on the way"
   (not possible at 10 m, and harmless). And a second approach accepts PX4's confirmation from the first one. That only matters
   if two messages get lost: the new confirmation, and the report of a Pause in the last metre. *Cost:* a batch to restart; a
   confusing message; the last one is less likely than the single lost message above. Tighten it when the flight code changes next.

### Task 7: the batch and the documentation

**37 of 37 flights passed,** on commit `4de68ae`: S7a–e 5 times each, S1–S5c 2 times each. No invalid run, no crash. The computer
kept up in every flight (longest estimator cycle 16 ms). The table, and what it does not show, is in
[`sim_runs/README.md`](../../sim_runs/README.md); the raw data on this computer are in `sim_runs/gps/`.

**Decided by the user during the batch:** 2 runs of S1–S5c instead of 5, so 37 flights instead of the plan's 55. The 10 runs each
that `process.md` §10 asks for before the first real flight are still to be flown.

Behind the numbers:

- **The first batch was stopped after 2 good flights** (S7a), because the flight code changed once more (see above). They do not count.
- **60 m took 25–40 s,** not the 20 s that 3 m/s would give: PX4 often flew slower. I did not look into why. The margins are
  large: at most 1.7 s without coming 1 m closer (limit 5 s), and 40 s in total (limit 90 s).
- **S7d, run 0, ended with "PX4 was given another target"** instead of "not in Hold any more": the news of the Return target came
  before the news of the mode. Both end the approach silently.
- **Pause and failsafe** were flown once more on the final commit: 4 of 4 checks passed.

**The how-to was tried out** by running its commands as written, without the Gazebo window, and with PX4's own take-off command
instead of QGC. A start on the ground was refused ("the drone is not armed"). In the air, one command flew the drone 60 m and
landed it 2.3 cm from the centre.

**Rulings**

1. **The plan's text is unchanged,** except for your own formatting. It still says 55 flights, and its S7c rule lacks "ends in Hold". *Cost:* read it
   together with this list.
2. **Not flown by anybody:** the checks by hand (geofence set in QGC, QGC's Pause button, take-over with the sticks). The steps
   are in `ros2_ws/README.md`. *Cost:* gaps until somebody does them.

**The reviewer's second pass** (the fixes and this documentation) found nothing new in the code: its points 1–6 are closed. It
found two important mistakes in the how-to, both corrected: it did not say what the drone does after a stop (up to 4 m further; Return
climbs to 30 m), and it used the sim's `landing.yaml` for the field, where three of its values are wrong. Three small ones, too.

**Status:** the plan's Tasks 1–7 and the review are done. Before the first real flight: S1–S5c 10 times each, and the checks by hand.

---

## `process.md` brought up to date (2026-12-24)

Asked for: update `process.md`, which was written before the simulation, and add the steps that come after it.

- **Section numbers are unchanged,** because code and documents refer to them.
- **⏳ marks everything the team has not agreed to yet:** the climb out of COMMIT, the variance limit that grows with distance, the S3 limits, the 18 cm rule and the GPS approach. They are decisions T1–T5 in the new part of §16. T6 (gusts at touch-down) has no solution yet.
- **Added without a mark,** because they are facts or only describe what was built: the board's size, PX4's behaviour, what is built and what is not, the topics `falcon_driver` must publish, the simulation as it is, and the results.
- **New steps after the simulation:** a simulation gate (ladder step 0), step 4b, the settings that differ on the drone (§11), what each outdoor measurement decides (§9), and a list of next steps (§13).

**Found while writing:**

- **Ladder steps 4 and 5 cannot be flown yet.** The landing node has no tested setting for "hover, do not descend" or "stop at the commit height".
- **Two rules contradict each other:** §11 wants Wi-Fi off during flights, but starting the GPS approach from a laptop needs a link to the Pi. It is part of decision T5.

**Rulings**

1. **The state of the driver, the Pi and the drone is what this repo shows,** plus your remark that a team member has `falcon_driver`. *Cost if wrong:* the table in §13 looks worse than reality; the team should correct it.
2. **The suggestions for T1–T6 are mine,** from the simulation results and the GPS design. *Cost:* none, the team decides.
