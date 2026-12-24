# Simulation Pipeline (Gazebo + PX4 SITL + ROS 2) Implementation Plan

**Goal:** A closed-loop simulation in which a simulated Kipa sensor, behaving like the real one (including its failure modes), drives a ROS 2 landing controller. The controller lands a PX4 SITL x500 on a static pad in Gazebo, and later on a moving pad, with automated pass/fail scenarios.

**Architecture:**

- **`landing_core`:** all landing logic (frames, measurement gating, pad Kalman filter, state machine, control law), in a plain C++17/Eigen library with unit tests and no ROS dependency.
- **`landing_offboard`:** a thin ROS 2 node that wraps the library for PX4 Offboard control (approach A).
- **`kipa_sim/fake_kipa_node`:** converts 250 Hz Gazebo ground truth into Kipa-shaped messages at 380 Hz, using a sensor model library that reproduces the measured noise, field of view, ranges and failure signature.
- **Gazebo worlds:** live in this repo and are started by us. PX4 attaches to the x500 they already contain.
- **`landing_bringup`:** launch files, parameters, a scenario runner and an evaluator.

**Tech Stack:**

- Ubuntu 24.04 (`px4` distrobox), ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8.15), `ros_gz_bridge`.
- PX4 v1.17.0 SITL (`~/Code/PX4-Autopilot`), `px4_msgs` `release/1.17` (`~/Code/ws_px4`), Micro XRCE-DDS Agent (UDP 8888), QGroundControl (Fedora host).
- C++17, Eigen3, gtest (`ament_cmake_gtest`); Python 3 (rclpy, numpy only) for the runner and evaluator.

**Spec:** [`process.md`](../../../process.md) §1–§8 and §10. The evidence behind every sensor number is in [`docs/reviews/2026-12-03-fact-check-process-and-review.md`](../../reviews/2026-12-03-fact-check-process-and-review.md). Read process.md §5–§8 before Tasks 3–6.

**Scope:** simulation only. Excluded: the real sensor driver (`falcon_driver`), the Raspberry Pi, hardware PX4 params and field tests. The message contract in Task 2 is shared with the hardware workstream.

## Global Constraints

These apply to every task.

**Environment**

- Run everything inside the container: `distrobox enter px4`, then `source /opt/ros/jazzy/setup.bash && source ~/Code/ws_px4/install/setup.bash`. Then build/source `ros2_ws`. Use bash (`.bash` files); zsh users replace `.bash` with `.zsh`.
- Do not modify `~/Code/PX4-Autopilot`. Worlds and models live in this repo and reach Gazebo through `GZ_SIM_RESOURCE_PATH`.

**Topics and messages**

- PX4 topic names (v1.17): `/fmu/out/vehicle_status_v1`, `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_attitude`, `/fmu/out/vehicle_land_detected`, `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`, `/fmu/in/vehicle_command`.
- Subscriptions to `/fmu/out/*` use `rclcpp::SensorDataQoS()` (BEST_EFFORT).
- Every message published to `/fmu/in/*` has **`timestamp = 0`**. PX4 then stamps it on receipt. Any other value is shifted by the agent's wall-clock offset and can look stale under sim time.
- `/fmu/out/*` timestamps are **never** used for timing. Messages are stamped on receipt with the node clock (`use_sim_time: true` in sim) and stored in time buffers.

**Sensor facts** (copied from process.md §2)

- 380 Hz frame rate.
- Field of view: radial cone, 60° nominal, detection fades to 0 at 65°.
- 6DOF needs ≥ 3 mapped, non-collinear beacons visible.
- `valid` is always `true`. Failures show as no output, inflated variance, frozen position, then a 10–35 cm jump on relock.
- Relocalization takes ~3.0 s.
- Pose σ ≈ 0.7 cm below 1.2 m, ≈ 2.5 cm at 2 m. Jitter ≈ 0.5 mm. Relative-angle noise ≈ 0.7 mrad.

**Pad map** (frame M, metres; +y points into the pad)

- Mapped beacons: 1665 (−Q,0,+Q), 1678 (−Q,0,0), 1672 (−Q,0,−Q), 1664 (+Q,0,+Q), 1671 (+Q,0,0), 1677 (+Q,0,−Q), with `Q = 19660/65536 = 0.299988`.
- Unmapped homing beacon 1668 at (0.0, −0.015, 0.29).

**Mount**

- `R_BS = [[0,0,1],[1,0,0],[0,1,0]]` (sensor → body FRD).
- Sim lever arm `t_BS = (0, 0, 0.127)` m FRD. The x500 skids sit 0.227 m below `base_link`, so the sensor is 0.10 m above the pad when landed.

**Ranges** (sim defaults; replace with outdoor measurements later)

- Small LEDs: 0.15 m to 8.0 m × `outdoor_scale` (default 0.72 → 5.8 m), emission cone ±80°.
- 1668: 0.40 m to 21.1 m × `outdoor_scale_1668` (default 0.80 → 16.9 m), emission cone ±65°.

**Starting thresholds** (process.md §6/§8, all in YAML, never hard-coded)

- Staleness 30 ms; σ_pos ≤ max(5 cm, `sigma_pos_rel_per_m`·d) with d = |p_MS| (sim 0.03; 0 = fixed 5 cm, which rejects every fake pose above ~3.3 m since Task 9's measured σ table, below the 5 m homing floor; pending team sign-off and the §9 outdoor sweep); σ_att ≤ 2°; freeze after 3 identical samples; settle 20 samples after a gap > 0.2 s; lost after 0.3 s.
- χ² 99 % (3 DOF) = 11.345; drift re-init after 20 rejections.
- Homing floor 5.0 m (10 s timeout). Commit height 0.35 m (sensor above pad). Commit when |e_xy| < 0.04 m and |v_rel_xy| < 0.10 m/s.
- Descent cone max(0.08, 0.2·h). Search timeout 30 s; bearing lost 0.5 s; recover timeout 3 s, climbing at 0.5 m/s; commit descent 0.35 m/s.
- Control loop 50 Hz.

**PX4 SITL params** (set via `PX4_PARAM_<NAME>=<value>` environment variables, applied by PX4's rcS at startup — **except `NAV_DLL_ACT`**, see its row; `start_px4.sh` (Task 11) sets and checks all of them)

| Param               | Value | Note                                                                                                                                                                                                                                                                                                                                                                                                       |
| ------------------- | ----- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `NAV_DLL_ACT`     | 0     | Headless runs have no GCS; the x500 airframe sets 2. **Set it after boot** with `px4-param set NAV_DLL_ACT 0`: `PX4_PARAM_NAV_DLL_ACT=0` does *not* take effect (measured 2026-12-20; 0 is the firmware default and the airframe `set-default`s 2). Runtime sets are autosaved to `build/px4_sitl_default/rootfs/parameters.bson`, so `px4-param reset` + `px4-param save` afterwards. |
| `COM_OBL_RC_ACT`  | 5     |                                                                                                                                                                                                                                                                                                                                                                                                            |
| `COM_OF_LOSS_T`   | 0.5   |                                                                                                                                                                                                                                                                                                                                                                                                            |
| `COM_RC_OVERRIDE` | 3     |                                                                                                                                                                                                                                                                                                                                                                                                            |
| `NAV_RCL_ACT`     | 2     |                                                                                                                                                                                                                                                                                                                                                                                                            |
| `COM_RCL_EXCEPT`  | 4     | **Sim only.** No RC exists in automated runs. The hardware value is 0 (process.md §11). S5b tests RC loss with 0.                                                                                                                                                                                                                                                                                   |

**Git**

- Commit after every task.
- Never commit `build/ install/ log/`, scenario output or bags.

## Review Focus

These are the most likely ways the sim misleads the team. Each has a pinned test in the owning task.

1. **The fake sensor is easier than reality**: no dropouts, no relock jumps, `valid=false` on loss. Expect the real failure signature. Pinned in Task 7 `FailureSignature.*` and Task 9 fidelity check.
2. **Frame or sign mistakes that cancel out in sim** but not on hardware, because the fake and the controller share a wrong convention. Expect the controller to recover the true pad position from the fake's output. Pinned in Task 7 `RoundTrip.*` (fake → `landing_core` inverse) and the Task 9 1668-triangulation check, which runs the *real-log* analysis tools on fake data.
3. **Engaging Offboard with stale or bad estimates**, or descending while the sensor is degraded. Expect hold or climb, never descent. Pinned in Task 6 `Fsm.NoDescentWhenUntrusted` and Task 12 S3.
4. **Sim time vs PX4 time.** Expect setpoints accepted and estimates aligned. Pinned in Task 10 `timestamp == 0` check and Task 3 `TimeBuffer.*`.
5. **PX4 leaving Offboard mid-landing** (failsafe, pilot switch, disarm). Expect the FSM to reset to IDLE and keep streaming hold setpoints. Pinned in Task 6 `Fsm.ModeLossResetsToIdle` and Task 12 S5/S5b.

---

## How the pieces connect (read once)

```
 Gazebo (world from this repo: pad + x500_0 with OdometryPublisher @250 Hz)
   │  gz topics: /clock, /model/x500_0/odometry, /model/<pad>/odometry (moving pad)
   ▼
 ros_gz_bridge ──► /clock, /sim/truth/drone_odom, /sim/truth/pad_odom   (nav_msgs/Odometry, sim time)
   ▼
 fake_kipa_node (kipa_sim) ──► /falcon/pose6dof, /falcon/relative_angles, /falcon/fov_report,
   │                           /falcon/heartbeat, /falcon/status        (same contract as the real driver)
   ▼
 landing_offboard_node ──► /fmu/in/offboard_control_mode, /fmu/in/trajectory_setpoint, /fmu/in/vehicle_command
   ▲                      ◄── /fmu/out/vehicle_status_v1, vehicle_local_position_v1, vehicle_attitude, vehicle_land_detected
   │
 MicroXRCEAgent udp4 -p 8888  ◄──►  PX4 SITL (attached to x500_0 via PX4_GZ_MODEL_NAME)  ◄──►  QGroundControl (host, UDP 14550)
```

**Startup order** (verified on this machine on 2026-12-05):

1. Gazebo world: `scripts/start_world.sh`.
2. PX4: `landing_bringup/scripts/start_px4.sh` (Task 11). PX4 reports "gazebo already running world" and attaches. By hand: `PX4_GZ_MODEL_NAME=x500_0 make px4_sitl gz_x500`.
3. `ros2 launch landing_bringup sim.launch.py`. It also starts the XRCE agent.
4. QGC on the host, for watching and manual mode switches.

**Verified facts this design relies on:**

- **Gazebo's stock pose topics are too slow.** `/world/<w>/pose/info` and `dynamic_pose/info` publish at only ~49 Hz, so we add `gz-sim-odometry-publisher-system` to the x500 include in our world (~244 Hz).
- **Odometry is the model frame's absolute world pose** (Gazebo ENU/FLU), *not* relative to the spawn pose. Measured 2026-12-20 with a yawed spawn: `/model/x500_0/odometry` equals the model's `/world/<w>/pose/info` entry. For the x500, `base_link` is 0.24 m above the model frame (`x500_base` has a model-level `<pose>0 0 .24</pose>`), so `T_W_base_link = T_W_model(odom) · Translation(0, 0, 0.24)`.
- **Our world SDF must declare no world-level `<plugin>`,** so that PX4's `server.config` (IMU, NavSat, AirPressure, Magnetometer, ApplyLinkWrench, etc.) is loaded. The variables come from `~/Code/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh`, which must be sourced before `gz sim`.
- **Home position:** `PX4_HOME_LAT=15.42734419 PX4_HOME_LON=73.9815321 PX4_HOME_ALT=121` sets the world origin to GEC Goa.
- **PX4 needs open stdin.** Started from a script without a terminal, PX4's `pxh>` prompt loops on EOF and fills disks (537 MB in 2 min). From a script, start it as `px4 -d` (no prompt, as `start_px4.sh` does) or as `sleep infinity | make px4_sitl gz_x500 …`.
- **Yaw conventions differ.** Gazebo yaw 0 means nose **east** (ENU/FLU), while PX4 yaw 0 means nose **north** (NED/FRD). A drone spawned at gz yaw 0 reports a PX4 heading of 90°. `landing_core` works only in NED; the conversion happens once, in `kipa_sim::truthToSensorPose` / `nedFromFluEnu`.
- **ROS timers under sim time** cannot fire faster than `/clock` updates (~250 Hz). The fake sensor therefore generates its 380 Hz frames inside the odometry callback, stamping each frame with its own time (Task 9).

## File structure

```
ros2_ws/src/
  falcon_interfaces/            msg + srv contract (shared with hardware driver)
    msg/{Pose6Dof,RelativeAngle,RelativeAngleCollection,FieldOfViewReport,Heartbeat,StatusMessage}.msg
    srv/InjectFault.srv
  landing_core/                 pure C++ library + gtests (no rclcpp)
    include/landing_core/{types,frames,time_buffer,gate,estimator,fsm}.hpp
    src/{frames,gate,estimator,fsm}.cpp
    test/{test_frames,test_time_buffer,test_gate,test_estimator,test_fsm}.cpp
  kipa_sim/
    include/kipa_sim/sensor_model.hpp, src/sensor_model.cpp      (pure C++, tested)
    include/kipa_sim/csv_export.hpp,  src/csv_export.cpp
    src/fake_kipa_node.cpp
    test/{test_sensor_model,test_roundtrip}.cpp
    models/kipa_pad/{model.config,model.sdf}
    models/kipa_pad_platform/{model.config,model.sdf}
    worlds/{kipa_landing.sdf.in,kipa_landing_moving.sdf.in}
    config/bridge.yaml, config/beacons.yaml
    scripts/start_world.sh
  landing_offboard/
    src/landing_offboard_node.cpp, src/px4_io.{hpp,cpp}
    test/test_px4_io.cpp
  landing_bringup/
    launch/sim.launch.py
    config/landing.yaml, config/scenarios/*.yaml
    scripts/{start_px4.sh,run_scenario.py,test_pilot.py,landing_monitor.py,summarize.py}
tools/falcon_log_analysis/run_all.sh     (modify: CSV-only mode, Task 9)
```

---

### Task 1: Workspace scaffold and environment

**Files:**

- Create: `ros2_ws/src/.gitkeep`, `ros2_ws/README.md`, `ros2_ws/env.sh`
- Modify: `.gitignore` (append `ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`, `sim_runs/`)

**Interfaces:**

- Produces: `source ros2_ws/env.sh` sources Jazzy, the `ws_px4` underlay, PX4's `gz_env.sh`, and `ros2_ws/install/setup.bash` if present. It also appends `ros2_ws/src/kipa_sim/models` to `GZ_SIM_RESOURCE_PATH`. Every later task uses it.

- [ ] **Step 1: Write `ros2_ws/env.sh`**

  - Bash. Resolve the repo path from the script location.
  - Export `PX4_DIR=${PX4_DIR:-$HOME/Code/PX4-Autopilot}` and `WS_PX4=${WS_PX4:-$HOME/Code/ws_px4}`.
  - Fail with a clear message if `$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh` is missing ("run `make px4_sitl` once").
- [ ] **Step 2: Verify**

  Run: `source ros2_ws/env.sh && echo $GZ_SIM_RESOURCE_PATH && ros2 interface show px4_msgs/msg/VehicleStatus | grep -c NAVIGATION_STATE_OFFBOARD`

  Expected: the path contains `ros2_ws/src/kipa_sim/models` and `Tools/simulation/gz/models`, and the output ends with `1`.
- [ ] **Step 3: Write `ros2_ws/README.md`**

  - The build command: `cd ros2_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo`.
  - The test command: `colcon test --event-handlers console_direct+ && colcon test-result --verbose`.
  - A pointer to this plan.
- [ ] **Step 4: Commit** — `git add ros2_ws .gitignore && git commit -m "sim: add ros2_ws scaffold and env script"`

### Task 2: `falcon_interfaces` message contract

**Files:**

- Create: `ros2_ws/src/falcon_interfaces/{package.xml,CMakeLists.txt}`, `msg/*.msg`, `srv/InjectFault.srv`

**Interfaces** (exact field lists; the hardware driver publishes the same):

```
# Pose6Dof.msg — sensor pose in pad map frame M (T_M<-S); header.frame_id = "pad_map"
std_msgs/Header header
uint64 seq                       # sensor frame counter
bool valid                       # always true on real hardware; do not use for logic
float64 x
float64 y
float64 z
float64 qw
float64 qx
float64 qy
float64 qz
float32 var_x
float32 var_y
float32 var_z
float32 var_h
float32 var_p
float32 var_r
# RelativeAngle.msg
uint32 id
float64 x_angle                  # rad; ray in sensor frame ∝ (tan x_angle, 1, tan z_angle)
float64 z_angle
float64 intensity
float64 width
# RelativeAngleCollection.msg
std_msgs/Header header
uint64 seq
RelativeAngle[] angles
# FieldOfViewReport.msg
std_msgs/Header header
uint64 seq
uint32[] beacon_ids
uint8[] sensor_counts
# Heartbeat.msg
uint8 INITIALIZING=0
uint8 RUNNING=1
uint8 ERROR=2
std_msgs/Header header
bool sensor_communication_ok
uint8 tracking_state
# StatusMessage.msg
std_msgs/Header header
uint8 severity
uint8 layer
uint16 event_code
string message
# srv/InjectFault.srv
uint8 DEGRADE=1                  # variance ramps up, then position freezes, then LOST, then relock jump
uint8 DROPOUT=2                  # pose output stops for duration_s, then relock jump
uint8 kind
float64 duration_s
float64 jump_m                   # magnitude of relock jump (0 = random in [0.10, 0.35])
---
bool accepted
```

- [ ] **Step 1: Create the package.** `ament_cmake` + `rosidl_default_generators`; depends on `std_msgs`.
- [ ] **Step 2: Build and verify**

  Run: `colcon build --packages-select falcon_interfaces && source install/setup.bash && ros2 interface show falcon_interfaces/msg/Pose6Dof | head -3`

  Expected: the first three lines show `std_msgs/Header header`.
- [ ] **Step 3: Commit** — `git commit -m "sim: add falcon_interfaces message contract"`

### Task 3: `landing_core` — types, frames, time buffer

**Files:**

- Create: `ros2_ws/src/landing_core/{package.xml,CMakeLists.txt}`, `include/landing_core/{types,frames,time_buffer}.hpp`, `src/frames.cpp`, `test/test_frames.cpp`, `test/test_time_buffer.cpp`

**Interfaces** (namespace `landing_core`; all vectors are Eigen double; NED = PX4 local frame):

```cpp
// types.hpp
struct PoseSample    { double t; Eigen::Vector3d p_MS; Eigen::Quaterniond q_MS;
                       Eigen::Vector3d var_pos; Eigen::Vector3d var_att; };
struct BearingSample { double t; uint32_t id; double x_angle; double z_angle; };
struct MountConfig   { Eigen::Matrix3d R_BS; Eigen::Vector3d t_BS; };
// frames.hpp
Eigen::Matrix3d vendorR_BS();                                        // [[0,0,1],[1,0,0],[0,1,0]]
Eigen::Vector3d padInSensor(const PoseSample& s);                    // p_S = -R_MS^T p_MS
Eigen::Vector3d padRelNed(const PoseSample& s, const MountConfig& m,
                          const Eigen::Quaterniond& q_NB);           // r_N, pad centre minus body origin
Eigen::Matrix3d covPosNed(const PoseSample& s, const MountConfig& m,
                          const Eigen::Quaterniond& q_NB, double floor_m);  // R_NM diag(var) R_NM^T + floor² I
Eigen::Vector3d padHeadingNed(const PoseSample& s, const MountConfig& m, const Eigen::Quaterniond& q_NB); // unit z_M in N
Eigen::Vector3d bearingRayNed(const BearingSample& b, const MountConfig& m, const Eigen::Quaterniond& q_NB); // unit
std::optional<Eigen::Vector3d> padRelFromBearing(const Eigen::Vector3d& ray_N, double h_body_above_pad); // nullopt if ray_N.z() < 0.1
double sensorHeightAbovePad(const Eigen::Vector3d& r_N, const MountConfig& m, const Eigen::Quaterniond& q_NB); // r_N.z - (R_NB t_BS).z
// time_buffer.hpp  (header-only template)
template<class T> class TimeBuffer { public: explicit TimeBuffer(double span_s);
  void push(double t, const T& v); std::optional<T> at(double t) const;  // linear interp; nullopt outside [oldest, newest + 0.02]
  std::optional<T> latest() const; };
// specialisations/overloads: Eigen::Vector3d (lerp), Eigen::Quaterniond (slerp)
```

`R_NM = R_NB · R_BS · R_MSᵀ`, where `R_NB` comes from `q_NB` (PX4 `vehicle_attitude.q`, FRD → NED, w,x,y,z).

- [ ] **Step 1: Write failing tests (`test_frames.cpp`).**

  Conventions used by every test:

  - The pad has yaw 0, so x_M = east, y_M = down (into the pad), z_M = north.
  - `R_MN = [[0,1,0],[0,0,1],[1,0,0]]` (NED → M).
  - The consistent sensor attitude is `R_MS = R_MN · R_NB · R_BS`. For a level drone with PX4 yaw 0 (nose north), `R_MS = I`.
  - Sim mount `t_BS=(0,0,0.127)`. Sensor height `h=1.0` means `p_MS=(0,-1,0)`.

  Tests:

  - `Frames.HoverOverPadLevel`:
    - Inputs: `q_MS` = identity, `q_NB` = identity.
    - Expect `padInSensor = (0, 1, 0)` ±1e-9.
    - Expect `padRelNed = (0, 0, 1.127)` ±1e-9.
    - Expect `sensorHeightAbovePad = 1.0`.
  - `Frames.NorthOffsetSignTest`: drone 1 m north of the pad (`p_MS=(0,-1,+1)`, `q_MS`/`q_NB` identity) → `padRelNed.x() == -1.0` ±1e-9 (pad is south).
  - `Frames.EastOffsetSignTest`: drone 1 m east of the pad (`p_MS=(+1,-1,0)`) → `padRelNed.y() == -1.0` ±1e-9 (pad is west).
  - `Frames.YawInvariantHeading`:
    - Inputs: drone yawed +30° (`q_NB` = 30° about z; `q_MS` from `R_MS = R_MN · R_NB · R_BS`).
    - Expect `padHeadingNed` = the same vector as at yaw 0, i.e. (1,0,0) north, ±1e-9.
    - Expect `padRelNed.head<2>()` unchanged ±1e-9.
  - `Frames.RollCompensation`: with drone rolled 10° and `q_MS` built consistently, the pad directly below the body origin still gives `|padRelNed.head<2>()| < 1e-9`.
  - `Frames.BearingStraightDown`: angles (0, 0), `q_NB` identity → ray `(0,0,1)`; `padRelFromBearing(ray, 5.0) == (0,0,5)`.
  - `Frames.BearingHorizontalRejected`: a ray with `z = 0.05` → `nullopt`.
- [ ] **Step 2: Write failing tests (`test_time_buffer.cpp`).**

  - `TimeBuffer.LinearInterp`: push (0, (0,0,0)) and (1, (2,0,0)) → `at(0.25) == (0.5,0,0)`.
  - `TimeBuffer.Slerp`: identity and 90° about z → `at(0.5)` is 45° about z within 1e-9.
  - `TimeBuffer.OutOfRange`: `at(-0.1)` → nullopt; `at(1.01)` → returns the newest value.
  - `TimeBuffer.Evicts`: with span 2 s, after pushing at t=10, `at(7)` → nullopt.
- [ ] **Step 3: Run and confirm failure.** `colcon build --packages-select landing_core && colcon test --packages-select landing_core` → link/compile errors or FAIL.
- [ ] **Step 4: Implement `frames.cpp` and `time_buffer.hpp`** per the interfaces. CMake: `add_library(landing_core SHARED ...)`, Eigen via `eigen3_cmake_module`, export include dirs, `ament_add_gtest` per test file.
- [ ] **Step 5: Run tests.** `colcon test --packages-select landing_core && colcon test-result --verbose` → all pass.
- [ ] **Step 6: Commit** — `git commit -m "landing_core: frames and time buffer with sign tests"`

### Task 4: `landing_core` — measurement gate

**Files:**

- Create: `include/landing_core/gate.hpp`, `src/gate.cpp`, `test/test_gate.cpp`

**Interfaces:**

```cpp
struct GateConfig { double stale_s=0.030, sigma_pos_max_m=0.05, sigma_pos_rel_per_m=0.0, sigma_att_max_deg=2.0;
                    int freeze_count=3, settle_count=20; double gap_s=0.2, lost_s=0.3;
                    double chi2_gate=11.345; int drift_reinit_count=20; };
enum class Verdict { Accept, RejectStale, RejectVariance, RejectFrozen, RejectSettling,
                     RejectInnovation, ReinitEstimator };
class MeasurementGate {
 public:
  explicit MeasurementGate(GateConfig c);
  // mahalanobis_sq: from PadEstimator (nullopt if estimator not initialised).
  // reinit_allowed: false at/below commit height.
  Verdict evaluate(const PoseSample& s, double now, std::optional<double> mahalanobis_sq, bool reinit_allowed);
  bool sixdofTrusted(double now) const;   // an Accept/Reinit within lost_s
  void reset();
};
```

The checks run in this order (the first failure wins):

1. Staleness (`now - s.t > stale_s`).
2. Variance (√max var_pos > max(σ_pos_max, σ_pos_rel·|p_MS|), or √max var_att > σ_att_max in rad, or any non-finite value in the pose; without that, a NaN first sample would initialise the estimator).
3. Freeze: `freeze_count` consecutive samples with bit-identical `p_MS`. The counter includes the current sample.
4. Settling: after any gap between consecutive samples > `gap_s`, the next `settle_count` samples that pass checks 1–3 return `RejectSettling`.
5. Innovation: maha² > chi2 → `RejectInnovation`. After `drift_reinit_count` consecutive `RejectInnovation` (each one passed checks 1–4), the next such sample returns `ReinitEstimator` if `reinit_allowed`, and the counter resets.

Otherwise the verdict is `Accept`.

- [ ] **Step 1: Write failing tests (`test_gate.cpp`)**, using samples at 380 Hz (dt = 1/380):
  - `Gate.AcceptsNominal`: 50 samples with σ 1 cm, maha² 1.0 → all `Accept`; `sixdofTrusted` is true.
  - `Gate.RejectsStale`: `now = s.t + 0.031` → `RejectStale`.
  - `Gate.RejectsHighVariance`: `var_pos.x = 0.06²` → `RejectVariance`; `var_att = (2.1°)²` → `RejectVariance`.
  - `Gate.RejectsFreeze`: three identical `p_MS` → the third returns `RejectFrozen`.
  - `Gate.SettleAfterGap`: a 0.25 s gap, then 25 good samples → the first 20 are `RejectSettling` and the 21st is `Accept`.
  - `Gate.LostAfterSilence`: last Accept at t=0 → `sixdofTrusted(0.29)` is true and `sixdofTrusted(0.31)` is false.
  - `Gate.DriftReinit`: 20 samples passing checks 1–4 with maha² 50 → `RejectInnovation`; the 21st → `ReinitEstimator` (`reinit_allowed=true`); with `reinit_allowed=false` → still `RejectInnovation`.
  - `Gate.RealFailureSignature`: replay the measured failure as a synthetic sequence:

    - σ ramps 1 cm → 89 cm over 200 samples;
    - then 97 frozen samples;
    - then 3.0 s of silence;
    - then samples jumped by 0.355 m.

    Expect: no `Accept` once σ > 5 cm; no `Accept` during the freeze; `sixdofTrusted` false during the silence; and the first post-gap samples are `RejectSettling`.
- [ ] **Step 2: Run → FAIL. Step 3: Implement `gate.cpp`. Step 4: Run → PASS.**
- [ ] **Step 5: Commit** — `git commit -m "landing_core: measurement gate for silent sensor failures"`

### Task 5: `landing_core` — pad estimator (Kalman filter)

**Files:**

- Create: `include/landing_core/estimator.hpp`, `src/estimator.cpp`, `test/test_estimator.cpp`

**Interfaces:**

```cpp
struct EstimatorConfig { bool moving_pad=false; double accel_noise=0.05;   // m/s^2/sqrt(s): 0.05 static, 1.0 moving
                         double drone_vel_noise=0.05;                       // m/s/sqrt(s), absorbs EKF velocity bias
                         double meas_floor_m=0.01; double bearing_sigma_rel=0.05, bearing_sigma_abs_m=0.3;
                         double init_vel_sigma=0.5; double reset_vel_inflation=0.3; };
class PadEstimator {
 public:
  explicit PadEstimator(EstimatorConfig c);
  void initialize(double t, const Eigen::Vector3d& r0, const Eigen::Matrix3d& R0);
  bool initialized() const;
  void predict(double t, const Eigen::Vector3d& v_drone_N);
  double mahalanobisSq(const Eigen::Vector3d& z, const Eigen::Matrix3d& R) const;
  void update(const Eigen::Vector3d& z, const Eigen::Matrix3d& R);
  void inflateVelocity();                                   // call when vxy/vz_reset_counter changes
  Eigen::Vector3d r() const; Eigen::Vector3d vPad() const; Eigen::Matrix<double,6,6> P() const;
  double lastUpdateTime() const;
};
Eigen::Matrix3d bearingCov(double h_m, const EstimatorConfig& c); // sigma = c.bearing_sigma_rel*h + c.bearing_sigma_abs_m, isotropic
```

**Algorithm** (not determined by the signatures):

- State `x = [r; v_pad]`, where `r` = pad minus drone (NED) and `v_pad` = pad velocity (NED).
- Predict over `dt = t − t_prev`:
  - `r ← r + (v_pad − v_drone)·dt`; `v_pad` unchanged.
  - `F = [[I, dt·I],[0, I]]`.
  - `Q = q_a²·[[dt³/3·I, dt²/2·I],[dt²/2·I, dt·I]] + diag(q_v²·dt·I, 0)`, with `q_a = accel_noise` and `q_v = drone_vel_noise`.
  - If `moving_pad == false`, `accel_noise` stays at its static value.
- Update: `H = [I 0]`, standard KF with Joseph-form covariance.
- 6DOF measurements use `z = padRelNed(...)` and `R = covPosNed(..., meas_floor_m)`.
- Bearing measurements use `padRelFromBearing(...)` and `bearingCov(h)`.

- [ ] **Step 1: Write failing tests (`test_estimator.cpp`):**
  - `Estimator.StaticConverges`:
    - Truth: pad fixed; drone hovering with `v_drone=0`; r = (2, −1, 5).
    - Feed 380 Hz measurements with 2 cm Gaussian noise and the matching R, for 5 s, with a fixed seed.
    - Expect `|r − truth| < 0.01` and `|vPad| < 0.05`.
  - `Estimator.DroneMotionPredicted`: the drone moves north at 1 m/s and measurements stop for 0.5 s → after `predict`, `r.x` decreased by 0.5 ±0.01.
  - `Estimator.MovingPadTracksVelocity`:
    - `moving_pad=true`; pad moving east at 2 m/s; drone hovering; noisy measurements.
    - Expect `vPad` within 0.1 m/s of (0, 2, 0) after 3 s.
    - Expect predicted `r` 0.5 s ahead within 0.08 m.
  - `Estimator.MahalanobisRejectsJump`: after converging, a measurement offset by 0.30 m with R = (1 cm)² → `mahalanobisSq > 11.345`.
  - `Estimator.BearingUpdateCoarse`: initialise from a bearing at h = 10 → `P` position σ ≈ `0.05·10 + 0.3 = 0.8` m ±1e-6.
- [ ] **Step 2: FAIL → Step 3: implement → Step 4: PASS.**
- [ ] **Step 5: Commit** — `git commit -m "landing_core: relative pad Kalman filter"`

### Task 6: `landing_core` — landing state machine and control law

**Files:**

- Create: `include/landing_core/fsm.hpp`, `src/fsm.cpp`, `test/test_fsm.cpp`

**Interfaces:**

```cpp
enum class State { IDLE, SEARCH, HOMING, TRACK, COMMIT, TOUCHDOWN, RECOVER, EXIT };
const char* toString(State);
struct FsmConfig { double homing_floor_m=5.0, homing_floor_timeout_s=10.0, commit_height_m=0.35,
  commit_exy_m=0.04, commit_vrel_m_s=0.10, cone_min_m=0.08, cone_slope=0.2, search_timeout_s=30.0,
  bearing_lost_s=0.5, recover_timeout_s=3.0, recover_climb_m_s=0.5, commit_descent_m_s=0.35,
  homing_descent_max_m_s=1.0, track_descent_max_m_s=0.8, track_descent_min_m_s=0.1,
  kp=1.0, ki=0.1, i_limit=0.5, vrel_max_m_s=2.0, estimate_fresh_s=1.0,
  descent_fresh_s=0.06, track_descent_vrel_max_m_s=0.3; };   // last two added by the final review on `sima`
struct FsmInputs { double t; bool armed; bool offboard_active; bool landed;
  bool sixdof_trusted; bool bearing_fresh; bool estimate_valid; double estimate_age_s;
  Eigen::Vector3d r_N; Eigen::Vector3d v_pad_N; Eigen::Vector3d v_drone_N; double h_sensor; };
struct Command { enum class Kind { HoldPosition, Velocity, SetModeHold, Disarm } kind;
                 Eigen::Vector3d v_N = Eigen::Vector3d::Zero(); };   // NED, +z = down
class LandingFsm { public: explicit LandingFsm(FsmConfig c);
  Command step(const FsmInputs& in); State state() const; double timeInState(double t) const; };
```

**Transitions** (process.md §8, exactly as listed there):

- **Mode loss:** from any of SEARCH, HOMING, TRACK or RECOVER, `!offboard_active || !armed` → IDLE. COMMIT keeps going only while `armed`; if Offboard is lost in COMMIT → IDLE as well. TOUCHDOWN → IDLE on `!armed` (done) or `!offboard_active` (a pilot taking over after a false `landed` must not get disarm commands).
- **Engage:** IDLE → SEARCH on `armed && offboard_active`.
- **From SEARCH:**
  - → TRACK if `sixdof_trusted`;
  - → HOMING if `bearing_fresh`;
  - → EXIT after `search_timeout_s`.
- **From HOMING:**
  - → TRACK if `sixdof_trusted`;
  - → RECOVER if `!bearing_fresh` for `bearing_lost_s`;
  - → EXIT if `h_sensor <= homing_floor_m + 0.3` for `homing_floor_timeout_s` without `sixdof_trusted`.
- **From TRACK:**
  - → COMMIT if `h_sensor <= commit_height_m + 0.02 && |r_N.xy| < commit_exy_m && |v_drone.xy − v_pad.xy| < commit_vrel_m_s && estimate_age_s <= descent_fresh_s` (COMMIT has no abort, so only on fresh data);
  - → HOMING if `!sixdof_trusted && bearing_fresh`;
  - → RECOVER if neither is trusted.
- **From COMMIT:** → TOUCHDOWN on `landed`.
- **From RECOVER:**
  - → TRACK if `sixdof_trusted`;
  - → HOMING if `bearing_fresh`;
  - → EXIT after `recover_timeout_s`.
- **EXIT** emits `SetModeHold` once, then goes to IDLE.

**Commands by state:**

- **IDLE / SEARCH:** `HoldPosition`.
- **TOUCHDOWN:** `Disarm` (repeated each step until `!armed`).
- **HOMING / TRACK:**
  - Horizontal: `v_xy = v_pad.xy + clamp(kp·e + ki·∫e, ±vrel_max)` with `e = r_N.xy`. The integral is clamped to ±`i_limit` and reset on every state change.
  - Vertical: `v_z` is positive (descend) only when `|e| < max(cone_min_m, cone_slope·h_sensor)` and `estimate_age_s <= descent_fresh_s` (fresh data, not merely `sixdof_trusted`, which lingers for `lost_s`). In TRACK, also only while `|v_drone.xy − v_pad.xy| < track_descent_vrel_max_m_s` (process.md §8).
    - HOMING: `v_z = min(homing_descent_max, 0.3·(h − floor) + 0.2)` while `h > floor`.
    - TRACK: `v_z = clamp(0.5·(h − commit), track_min, track_max)` while `h > commit + 0.02`.
    - Otherwise `v_z = 0`.
- **COMMIT:** `v_xy = v_pad.xy + kp·e` (no integral), `v_z = commit_descent_m_s`.
- **RECOVER:** `v_xy = v_pad.xy`, `v_z = −recover_climb_m_s`.

- [ ] **Step 1: Write failing tests (`test_fsm.cpp`)**, one per transition plus these pinned behaviours:
  - `Fsm.EngageOnlyWhenArmedAndOffboard`: armed but not offboard → stays IDLE; both → SEARCH.
  - `Fsm.ModeLossResetsToIdle`: from TRACK with `offboard_active=false` → IDLE, and the Command is `HoldPosition`.
  - `Fsm.NoDescentWhenUntrusted`: in TRACK with `sixdof_trusted=false` and `bearing_fresh=false` → the next state is RECOVER, and `v_z < 0` (climb).
  - `Fsm.ConeGateHoldsAltitude`: TRACK, h = 2.0, |e| = 0.5 (> 0.4) → `v_z == 0`.
  - `Fsm.TrackFloorAtCommitHeight`: TRACK, h = 0.37, |e| = 0.06 (inside cone 0.08 but > commit 0.04) → `v_z == 0` and the state stays TRACK.
  - `Fsm.CommitEntry`: TRACK, h = 0.36, |e| = 0.03, v_rel = 0.05 → COMMIT with `v_z == 0.35`.
  - `Fsm.HomingFloorTimeout`: HOMING at h = 5.1 for 10.1 s without 6DOF → EXIT; the next step emits `SetModeHold`, then IDLE.
  - `Fsm.RecoverTimeout`: RECOVER for 3.1 s with no signal → EXIT.
  - `Fsm.MovingPadFeedForward`: TRACK with e = 0 and `v_pad = (0, 2, 0)` → `v_N.y == 2.0`.
  - `Fsm.TouchdownDisarms`: COMMIT with `landed=true` → TOUCHDOWN emitting `Disarm`.
  - Added by the final review on `sima`: `Fsm.NoDescentOnStaleEstimateWhileStillTrusted`, `Fsm.TrackHoldsAltitudeWhileDrifting`, `Fsm.NoCommitOnStaleEstimate`, and TOUCHDOWN in `Fsm.ModeLossFromEveryActiveState`.
- [ ] **Step 2: FAIL → Step 3: implement → Step 4: PASS.**
- [ ] **Step 5: Commit** — `git commit -m "landing_core: landing FSM and control law"`

### Task 7: `kipa_sim` — sensor model library (no ROS)

**Files:**

- Create: `ros2_ws/src/kipa_sim/{package.xml,CMakeLists.txt}`, `include/kipa_sim/sensor_model.hpp`, `src/sensor_model.cpp`, `include/kipa_sim/csv_export.hpp`, `src/csv_export.cpp`, `config/beacons.yaml`, `test/test_sensor_model.cpp`, `test/test_roundtrip.cpp`

**Interfaces:**

```cpp
namespace kipa_sim {
struct Beacon { uint32_t id; Eigen::Vector3d p_M; bool mapped; bool high_power; };
struct SensorModelConfig {
  std::vector<Beacon> beacons; double fov_nominal_deg=60, fov_max_deg=65;
  double small_min_m=0.15, small_max_m=8.0, outdoor_scale=0.72, small_emit_deg=80;
  double hp_min_m=0.40, hp_max_m=21.1, outdoor_scale_1668=0.80, hp_emit_deg=65;
  double frame_rate_hz=380.0, latency_s=1.0/380.0;
  double bias_tau_s=0.5, jitter_pos_m=0.0005, att_bias_deg=0.4, att_jitter_deg=0.01, angle_noise_rad=0.0007;
  double pos_bias_scale=1.0;   // 0 = no position bias (noise-off tests)
  std::vector<double> sigma_table_d_m, sigma_table_m;  // sigma(d) points (Task 9, see below)
  double relocalize_s=3.0, degrade_rate_per_s=1.0/60.0; uint32_t seed=1; };
// Position sigma vs sensor-to-map-origin distance d: piecewise linear through the table,
// constant below its first point, last-segment slope beyond its last (Task 9; was
// max(0.007, 0.0125 * d_m), which was +31-47 % against the real log at 0.6-1.4 m):
double biasSigmaPos(double d_m, const SensorModelConfig& c);
struct Truth { double t; Eigen::Isometry3d T_M_S; };          // sensor pose in pad map frame
struct PoseOut  { Eigen::Vector3d p; Eigen::Quaterniond q; Eigen::Vector3d var_pos, var_att; };
struct AngleOut { uint32_t id; double x_angle, z_angle, intensity, width; };
struct Frame { double t; uint64_t seq; std::optional<PoseOut> pose;
  std::vector<AngleOut> angles; std::vector<std::pair<uint32_t,uint8_t>> fov; bool fault_active; };
class SensorModel {
 public:
  explicit SensorModel(SensorModelConfig c);
  Frame step(const Truth& truth);                 // one sensor frame
  bool injectFault(uint8_t kind, double duration_s, double jump_m);  // InjectFault kinds; returns `accepted` (DEGRADE only while NORMAL with 6DOF; DROPOUT needs duration_s > 0)
  bool visible(const Beacon& b, const Eigen::Isometry3d& T_M_S, double* radial_deg = nullptr) const;
  static bool nonCollinear(const std::vector<Eigen::Vector3d>& pts);   // some triple with triangle area > 0.01 m^2
};
}
```

**Algorithm** (the realism that matters):

1. **Visibility per beacon.**
   - `p_S = T_M_Sᵀ·b` (beacon in sensor frame); require `p_S.y > 0`.
   - Radial angle `θ = atan(√(tan²xa + tan²za))`, where `xa = atan2(p_S.x, p_S.y)` and `za = atan2(p_S.z, p_S.y)`.
   - Visible if `θ ≤ 60°`. Between 60° and 65°, visible with probability `(65 − θ)/5`.
   - Range: `d = |p_S|` within [min, max·scale] for that beacon type.
   - Emission: the angle between the pad up-normal (−y_M) and the direction beacon → sensor must be ≤ the beacon's emit angle.
2. **Relative angles.** Every visible beacon gets `xa, za` + N(0, angle_noise). Intensity = `min(150, 20/d²)` and width = `0.06/d` (×80 for 1668). These are cosmetic only.
3. **6DOF.**
   - Available iff ≥ 3 mapped beacons are visible and `nonCollinear`.
   - Position = truth + bias + jitter. Bias is a *smooth* process per axis: an Ornstein–Uhlenbeck process with τ = `bias_tau_s` followed by a first-order lag with the same τ, scaled ×√2 so its stationary σ is `biasSigmaPos(d)`. `jitter_pos_m` is the **white** jitter σ. Fact-check C3's "0.35–0.65 mm" is what `pose_stats.py` prints as `std(second difference) / √6`, which for white noise equals σ. (Corrected in Task 9: Task 7 read it as the raw second-difference std and divided by √6 again, making the fake ~2.4× too smooth.) On that statistic a plain OU bias gives ~0.9 mm at d = 1 m, noisier than the log; the smooth bias plus 0.5 mm white gives ~0.5 mm, as measured.
   - Attitude uses the same structure with `att_bias_deg` and `att_jitter_deg`.
   - Reported variance: `var = biasSigmaPos(d)²`, quantized down to a multiple of 2⁻¹⁶. Attitude: `var = (att_bias_deg in rad)²`, quantized.
4. **Failure signature** (a state machine inside the model):
   - **NORMAL → LOST** when 6DOF becomes unavailable: emit no pose.
   - **LOST → NORMAL** only after availability has been continuous for `relocalize_s`. On relock, the bias is re-drawn and the first pose carries a jump (see DEGRADE).
   - **DEGRADE** (injected, or a Poisson event at `degrade_rate_per_s`):
     - Over 0.3 s, the reported σ ramps from nominal to U(0.15, 0.9) m while the bias drifts linearly to a random direction × U(0.10, 0.35) m (or `jump_m`).
     - Then the position freezes (bit-identical) for 0.25 s.
     - Then LOST for `relocalize_s`.
     - Then relock with the bias snapped back to nominal. That produces the 10–35 cm jump, as the real log shows.
   - **DROPOUT** (injected): LOST for `duration_s`, then relock as above.
   - `valid` is never false; `fault_active` = state ≠ NORMAL (for the evaluator only).

- [ ] **Step 1: Write `config/beacons.yaml`** with the 7 beacons from Global Constraints (1668: `mapped: false, high_power: true`).
- [ ] **Step 2: Write failing tests (`test_sensor_model.cpp`)**, using the sensor centred above the pad, looking down (`R_MS = I`, `p_MS = (0,−h,0)`, as in Task 3) and a fixed seed:

  - `Geometry.AllSixAt1m`: h = 1.0 → 6 mapped beacons visible, pose present.
  - `Geometry.CornersLostNearGround`: h = 0.19 → corners at 65.9° are invisible, and the edges at 57.6° are visible. That leaves only 2 mapped beacons, so there is no pose. h = 0.26 (corners at 58.5°) → pose present.
  - `Geometry.NothingVeryLow`: h = 0.13 → zero mapped beacons visible (edges at 66.6°).
  - `Geometry.SmallLedRangeOutdoor`: h = 5.9 → no pose (5.76 m max); h = 5.5 → pose present.
  - `Geometry.HomingBeaconRange`: with the sensor directly above 1668 looking down, 1668 is visible at a distance of 16 m and invisible at 17.5 m (outdoor_scale_1668 0.80).
  - `Geometry.CollinearColumnRejected`: only the x = −Q column visible (sensor offset so the +Q column is outside the FOV) → no pose.
  - `Noise.Rate`: 3800 frames → `seq` increments by 1 and `t` spacing = 1/380 ±1e-9.
  - `Noise.JitterSmall`: at h = 1, `std(second difference) / √6` of position over 2000 frames (the `pose_stats.py` statistic) lies in [0.0003, 0.0010] m.
  - `Noise.ReportedSigmaMatchesLog` (Task 9 version): the reported variance follows the measured table. The defaults are the real log's healthy worst-axis medians per band, 0.78, 1.03, 1.70, 2.92, 3.34 cm at d = 0.920, 1.076, 1.497, 2.028, 2.281 m (4, 7, 19, 56, 73 steps of 2⁻¹⁶). Checked at the table points, between them, below, and beyond (5 m → 397 steps).
  - `FailureSignature.NeverInvalid`: every emitted pose across a DEGRADE has `fault_active` set during the episode, and no pose struct field marks it invalid.
  - `FailureSignature.DegradeShape`: inject DEGRADE(jump 0.3):
    - reported σ exceeds 0.15 m;
    - then ≥ 90 consecutive bit-identical positions;
    - then no pose for 3.0 ±0.01 s;
    - then the first pose differs from the last frozen one by 0.3 ±0.05 m.
  - `FailureSignature.Seeded`: same seed → identical first 1000 frames.
- [ ] **Step 3: Write failing tests (`test_roundtrip.cpp`)**, linking `landing_core`. These pin Review Focus #2.

  - `RoundTrip.PadRecoveredFromFakePose`:
    - Use random drone poses (seeded, 200 cases): position within 5 m of the pad, roll/pitch ≤ 20°, any yaw.
    - Build `T_M_S` from the Gazebo chain (Task 9's `truthToSensorPose`, defined here as a free function in `sensor_model.hpp`; see its Interfaces).
    - Turn noise off.
    - Expect `landing_core::padRelNed(pose, mount, q_NB)` to equal the true pad-minus-body vector in NED within 1e-6.
  - `RoundTrip.BearingPointsAtHomingBeacon`: the ray from `bearingRayNed` for 1668 passes within 1e-6 rad of the true direction to 1668.

  Add to `sensor_model.hpp`:

  ```cpp
  // Gazebo world is ENU, model frames are FLU. Pad link frame: origin at pad top-surface centre.
  // R_padlink_M = [[1,0,0],[0,0,1],[0,-1,0]]  (x_M = pad +X, y_M = pad -Z (into pad), z_M = pad +Y)
  Eigen::Isometry3d truthToSensorPose(const Eigen::Isometry3d& T_W_bodyFLU, const Eigen::Isometry3d& T_W_padlink,
                                      const Eigen::Matrix3d& R_BS, const Eigen::Vector3d& t_BS);  // returns T_M_S
  Eigen::Quaterniond nedFromFluEnu(const Eigen::Quaterniond& q_W_FLU);   // q_NB for tests: R_NED_ENU * R * R_FLU_FRD
  ```

  `T_W_S = T_W_bodyFLU · T_FLU_FRD · (R_BS, t_BS)` with `R_FLU_FRD = diag(1,−1,−1)`, and `T_M_S = (T_W_padlink · T_padlink_M)⁻¹ · T_W_S`.
- [ ] **Step 4: Run → FAIL; implement `sensor_model.cpp`; run → PASS.**
- [ ] **Step 5: Implement `csv_export.{hpp,cpp}`.** `class CsvExporter { CsvExporter(std::string dir); void write(const Frame&); }` writes `pose_6dof.csv` (`idx,valid,x,y,z,qw,qx,qy,qz,var_x,var_y,var_z,var_h,var_p,var_r`), `relative_angles.csv` (`frame_idx,beacon_id,x_angle_rad,z_angle_rad,x_angle_deg,z_angle_deg,intensity,width`) and `fov_report.csv` (`idx,beacon_id,sensor_count`). These are byte-compatible headers with `Raw/raw_csv`. `idx` = `seq`; `valid` = 1; `sensor_count` = 3 if θ < 45°, 2 if θ < 55°, else 1 (a cosmetic rule).
- [ ] **Step 6: Commit** — `git commit -m "kipa_sim: sensor model with measured noise and failure signature"`

### Task 8: Gazebo assets — pad model, worlds, start script

**Files:**

- Create:
  - `kipa_sim/models/kipa_pad/{model.config,model.sdf}`
  - `kipa_sim/worlds/kipa_landing.sdf.in`
  - `kipa_sim/scripts/start_world.sh`
  - `kipa_sim/CMakeLists.txt` (install `models worlds scripts config` to `share/kipa_sim`)

**Interfaces:**

- **`kipa_pad`:**
  - Static model; link `pad_link` with its origin **at the top-surface centre**.
  - Changed 2026-12-22 to look like the real pad: a 0.75 × 0.75 × 0.02 m board (14 squares of 5 cm plus a border of about 2.5 cm on each side) with its top at z = 0.15 m, standing on four wheels. Only the board collides. It is generated by `scripts/make_pad_model.py`. (It was a plain 1.0 × 1.0 × 0.04 box.)
  - Seven small visual cylinders (r 0.02, h 0.005, emissive red) at the beacon positions converted to the pad link frame (`p_link = R_padlink_M · p_M`). 1668 is drawn larger (r 0.04).
- **`kipa_landing.sdf.in`:**
  - A copy of PX4 `Tools/simulation/gz/worlds/default.sdf` (physics 0.004 s, no world plugins), renamed `<world name="kipa_landing">`.
  - Adds `<include><uri>model://kipa_pad</uri><name>landing_pad</name><pose>@PAD_POSE@</pose></include>`.
  - Adds the drone:

    ```xml
    <include><uri>model://x500</uri><name>x500_0</name><pose>@DRONE_POSE@</pose>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_publish_frequency>250</odom_publish_frequency><dimensions>3</dimensions></plugin></include>
    ```
- **`start_world.sh WORLD_TEMPLATE PAD_POSE DRONE_POSE [--gui]`:**
  - Renders the template with `sed` into `$XDG_RUNTIME_DIR/kipa_worlds/<name>.sdf`.
  - Sources `ros2_ws/env.sh`.
  - Runs `gz sim -r -s <file>`, plus `gz sim -g` if `--gui`.
  - Poses are `"x y z roll pitch yaw"`. Defaults: pad `0 0 0.15 0 0 0`, drone `6 4 0.24 0 0 0`.

- [ ] **Step 1: Create the model and world template; write `start_world.sh`.**
- [ ] **Step 2: Verify the world alone**

  Run: `ros2_ws/src/kipa_sim/scripts/start_world.sh ros2_ws/src/kipa_sim/worlds/kipa_landing.sdf.in & sleep 8; gz topic -l | grep -E 'kipa_landing/clock|x500_0/odometry|imu'`

  Expected: lines for clock, odometry and imu (four lines: the odometry publisher also advertises `odometry_with_covariance`). The imu line proves PX4's server.config loaded.
- [ ] **Step 3: Verify PX4 attaches.** In a second terminal:

  ```bash
  cd ~/Code/PX4-Autopilot && PX4_GZ_MODEL_NAME=x500_0 PX4_HOME_LAT=15.42734419 PX4_HOME_LON=73.9815321 PX4_HOME_ALT=121 \
    make px4_sitl gz_x500
  ```

  Expected: `gazebo already running world: kipa_landing`, then `PX4_GZ_MODEL_NAME set, PX4 will attach to existing model`, then `home set` within ~20 s. Without QGC connected, first `param set NAV_DLL_ACT 0` at `pxh>` (the env var does not work for this param; `param reset NAV_DLL_ACT` + `param save` afterwards). At `pxh>`, `commander takeoff` climbs, and `commander land` lands. Headless, the same commands work from `build/px4_sitl_default/rootfs/` as `../bin/px4-commander takeoff` etc. The pad is visible in the GUI.
- [ ] **Step 4: Measure the odometry rate.** `timeout 5 gz topic -e -t /model/x500_0/odometry | grep -c '^header'` → ≥ 1150 (≈ 230+ Hz).
- [ ] **Step 5: Commit** — `git commit -m "kipa_sim: pad model, landing world, start script"`

### Task 9: `fake_kipa_node` + bridge + fidelity check against the real log

**Files:**

- Create: `kipa_sim/src/fake_kipa_node.cpp`, `kipa_sim/config/bridge.yaml`, `kipa_sim/launch/fake_kipa.launch.py`
- Modify: `tools/falcon_log_analysis/run_all.sh` (add `CSV_ONLY=1` mode)

**Interfaces:**

- **`bridge.yaml`** (`ros_gz_bridge parameter_bridge`, direction GZ_TO_ROS):
  - `/clock` → `rosgraph_msgs/msg/Clock`;
  - `/model/x500_0/odometry` → `/sim/truth/drone_odom` (`nav_msgs/msg/Odometry`);
  - optional `/model/landing_pad/odometry` → `/sim/truth/pad_odom`.
- **`fake_kipa_node` parameters:**
  - `use_sim_time: true`
  - `base_link_in_model: [0, 0, 0.24]` (x500: `base_link` above the model frame that odometry reports; replaces the former `drone_spawn_pose`)
  - `pad_pose: [x,y,z,r,p,y]`
  - `pad_moving: false`
  - `mount_t_BS: [0,0,0.127]`
  - `beacons_file`
  - every `SensorModelConfig` field (same names)
  - `csv_dir: ""` (empty = off)
  - `fault_schedule: []` — flat list of triples `[trigger_h_m, kind, duration_s, ...]`; each fires once when the sensor height crosses below `trigger_h_m`
- **Publishes:**
  - `/falcon/pose6dof`, `/falcon/relative_angles`, `/falcon/fov_report` with QoS `rclcpp::SensorDataQoS().keep_last(50)`;
  - `/falcon/heartbeat` at 1 Hz, reliable;
  - `/falcon/status`, reliable: "Lost tracking, attempting to relocalize" and "Locked on position" on transitions;
  - `/kipa_sim/fault_active` (`std_msgs/Bool`).
- **Service:** `/kipa_sim/inject_fault` (`falcon_interfaces/srv/InjectFault`). `accepted` = the return value of `SensorModel::injectFault()`. The node `static_assert`s that `kipa_sim::kFaultDegrade`/`kFaultDropout` equal the generated `InjectFault::Request::DEGRADE`/`DROPOUT`.
- **Timing** (decided):
  - On each drone odometry message at sim time `t_k`, generate every sensor frame whose time lies in `(t_{k−1}, t_k]` on the 1/380 grid.
  - For each frame, interpolate the truth pose at `t_f − latency_s` between the last two odometry samples (lerp / slerp).
  - Stamp the frame `t_f`.
- **World pose:** `T_W_body = T_W_model(odom) · Translation(base_link_in_model)`. Odometry is the model frame's absolute world pose, *not* spawn-relative (measured 2026-12-20; see "Verified facts"). Pad: `pad_pose` (for `kipa_pad`, `pad_link` is the model frame), or the pad odometry if moving (check the platform's model-to-pad offset the same way in Task 13). Add a unit test for this odom → `T_W_body` adapter: `RoundTrip.*` starts from `T_W_body`, so it does not cover it.

- [ ] **Step 1: Implement the node and the launch file.** The launch file starts `ros_gz_bridge` with `bridge.yaml` plus `fake_kipa_node`, with params from the args.
- [ ] **Step 2: Open-loop checks.** Run them with the world, PX4 and the launch running; fly with `commander takeoff` and QGC.

  - **Static hover about 1 m over the pad:**
    - `ros2 topic hz /falcon/pose6dof` → 375–385 Hz.
    - `/falcon/pose6dof` `y` ≈ −(z_base − 0.127 − 0.15) within 0.05 m, where `z_base` = drone base_link height above ground (= `/sim/truth/drone_odom` z + 0.24, because odometry reports the model frame); 0.15 = pad top.
  - **Sign:** fly 1 m north of the pad → `/falcon/pose6dof` `z` ≈ +1 (z_M = north; the sensor is north of the pad). Fly 1 m east → `x` ≈ +1.
  - **Altitude sweep:** with `commander takeoff` at `MIS_TAKEOFF_ALT=8`, pose output stops above ~5.8 m sensor height, and `/falcon/relative_angles` still contains id 1668.
- [ ] **Step 3: Add CSV-only mode to `tools/falcon_log_analysis/run_all.sh`.**

  - With `CSV_ONLY=1`, steps 01–02 and 09–15 are skipped.
  - Steps 03–08 run on the given CSV dir.
- [ ] **Step 4: Fidelity check (the gate for using the fake at all).**

  - Record 60 s of hand-flown motion over the pad (QGC Position mode, heights 0.7–3 m) with `csv_dir:=/tmp/fake_csv`.
  - Then run `CSV_ONLY=1 OUT=/tmp/fake_an tools/falcon_log_analysis/run_all.sh none /tmp/fake_csv`.

  Expected, compared with the real-log numbers in the fact-check §6:

  - `06_model_sel` picks `tan`.
  - `08_report_1668` triangulates 1668 within 0.02 m of (0.0, −0.015, 0.29). This proves angle and frame conventions match the real tools.
  - `04_pose_stats` reports σ medians within ±30 % of the real ones for the same distance bands.
  - Second-difference jitter is 0.3–1.0 mm.

  Record the numbers in `ros2_ws/src/kipa_sim/FIDELITY.md`.
- [ ] **Step 5: Commit** — `git commit -m "kipa_sim: fake_kipa_node with sim-time frame generation and fidelity check"`

### Task 10: `landing_offboard` node (approach A)

**Files:**

- Create: `ros2_ws/src/landing_offboard/{package.xml,CMakeLists.txt}`, `src/px4_io.hpp`, `src/px4_io.cpp`, `src/landing_offboard_node.cpp`, `test/test_px4_io.cpp`
- Added on `sima`: `src/landing_controller.{hpp,cpp}` + `test/test_landing_controller.cpp` (the node's logic as a ROS-free, tested class), and `ros2_ws/src/landing_bringup/config/landing.yaml` (needed by Step 3; Task 11 adds the package around it). See the sima worklog, Task 10.

**Interfaces:**

```cpp
// px4_io.hpp — pure message builders (testable without a running graph)
px4_msgs::msg::OffboardControlMode makeOffboardMode(landing_core::Command::Kind k);   // position for HoldPosition, velocity for Velocity
px4_msgs::msg::TrajectorySetpoint  makeHoldSetpoint(const Eigen::Vector3d& p_N, float yaw);  // velocity = NaN
px4_msgs::msg::TrajectorySetpoint  makeVelocitySetpoint(const Eigen::Vector3d& v_N, float yaw); // position = NaN
px4_msgs::msg::VehicleCommand      makeSetModeHold();     // cmd 176, param1=1, param2=4 (AUTO), param3=3 (LOITER)
px4_msgs::msg::VehicleCommand      makeDisarm();          // cmd 400, param1=0
// all builders: timestamp = 0; commands: target_system=1, target_component=1, source_system=1, source_component=1, from_external=true
```

**Node behaviour:**

- Parameters: all of `GateConfig`, `EstimatorConfig` and `FsmConfig`, plus `mount_t_BS`, loaded from `landing_bringup/config/landing.yaml`.
- Subscribes to `/falcon/pose6dof` and `/falcon/relative_angles`, plus the four `/fmu/out` topics with `SensorDataQoS`.
- Pushes attitude and local position/velocity into `TimeBuffer`s (2 s) **stamped on receipt** (`now()`).
- On each pose: interpolate `q_NB` at the stamp; run `MeasurementGate` with `maha²` from the estimator; `predict` to the stamp; then `update` / `initialize` / re-init according to the verdict. `reinit_allowed = h_sensor > commit_height_m`.
- On each 1668 bearing: use it only if 6DOF is not trusted.
- A 50 Hz timer:
  1. Build `FsmInputs` (`bearing_fresh` = a 1668 bearing accepted within `bearing_fresh_s`, 0.1 s; the FSM itself waits `bearing_lost_s`, so using that here as well would double the spec's 0.5 s).
  2. Call `step`.
  3. Publish `OffboardControlMode` + `TrajectorySetpoint` **every tick, in every state**. `HoldPosition` latches the position and yaw on entry; the yaw is held in all states. Both follow the drone unless PX4 is armed **and** in Offboard: PX4 stays in Offboard after a landing disarms it, and arming with an old hold still latched would fly the drone back to it. In TOUCHDOWN keep commanding the commit descent, because PX4 reads a hold above the drone as a take-off request.
  4. Publish a `VehicleCommand` for SetModeHold or Disarm, and repeat it (0.5 s) until it has taken effect: `/fmu/in` is best effort.
  5. Publish `/landing/state` (`std_msgs/String`) on change.
  6. Publish `/landing/pad_rel` (`geometry_msgs/Vector3Stamped`) at 50 Hz.
- `offboard_active` = `nav_state == 14`; `armed` = `arming_state == 2`; `landed` from `vehicle_land_detected.landed`.
- A change in `vxy_reset_counter` / `vz_reset_counter` → `inflateVelocity()`.
- When the FSM enters SEARCH (engagement), reset the estimator and gate if `now − estimator.lastUpdateTime() > estimate_fresh_s`.

Steps:

- [ ] **Step 1: Write failing tests (`test_px4_io.cpp`):**

  - `Px4Io.TimestampsZero`: every builder output has `timestamp == 0`.
  - `Px4Io.VelocityModeFlags`: `Velocity` → `velocity=true` and `position=false`; the setpoint's position is all NaN.
  - `Px4Io.HoldModeFlags`: the inverse of `VelocityModeFlags`.
  - `Px4Io.SetModeHoldParams`: `command == 176`, params (1, 4, 3), `from_external` true.
- [ ] **Step 2: FAIL → implement → PASS.**
- [ ] **Step 3: Manual SITL check.**

  - Run the world, PX4 (with the sim `PX4_PARAM_*` from Global Constraints, and `NAV_DLL_ACT` set at runtime as its row says), `MicroXRCEAgent udp4 -p 8888`, `fake_kipa.launch.py`, and `ros2 run landing_offboard landing_offboard_node --ros-args --params-file .../landing.yaml -p use_sim_time:=true`.
  - In QGC: take off to 10 m and switch to Offboard.

  Expected: `/landing/state` goes IDLE → SEARCH → HOMING or TRACK → … → COMMIT → TOUCHDOWN, and the drone lands on the pad and disarms. Switching QGC to Position mid-descent → state IDLE, and the drone holds.

  If engaging Offboard immediately triggers Return in SITL, the RC-loss failsafe is active. Confirm `PX4_PARAM_COM_RCL_EXCEPT=4` is set (sim only).
- [ ] **Step 4: Commit** — `git commit -m "landing_offboard: approach-A PX4 wrapper"`

### Task 11: `landing_bringup` — one-command sim launch

**Files:**

- Create: `ros2_ws/src/landing_bringup/{package.xml,CMakeLists.txt}`, `launch/sim.launch.py`, `config/landing.yaml`, `scripts/start_px4.sh`, `test/{test_sim_launch.py,test_start_px4.sh}`
  - On `sima`, `config/landing.yaml` already exists (Task 10) with the `landing_offboard_node` section; add the `fake_kipa_node` section.

**Interfaces:**

- **`landing.yaml`:** every threshold from Global Constraints under the `landing_offboard_node` and `fake_kipa_node` keys, including the ones added on `sima`: `sigma_pos_rel_per_m: 0.03`, `descent_fresh_s: 0.06`, `track_descent_vrel_max_m_s: 0.3`.
  - The `fake_kipa_node` section repeats the `SensorModelConfig` defaults, and a test compares the two. Change both together.
  - Values that belong to one run (`pad_pose`, `pad_moving`, `csv_dir`, `fault_schedule`, `seed`) are launch arguments, not YAML.
- **`sim.launch.py` args:** `pad_pose`, `pad_moving`, `csv_dir`, `fault_schedule`, `seed`, and `params_file` (default: `landing.yaml`; give a full copy of it, because missing values fall back to the built-in defaults). (`drone_spawn_pose` is only for `start_world.sh`: the fake uses absolute odometry.)
  - It starts the bridge, `fake_kipa_node`, `landing_offboard_node` (all `use_sim_time:=true`) and, last, `MicroXRCEAgent udp4 -p 8888` (ExecuteProcess). If an argument is refused, an agent started earlier would be left running.
  - A typed argument beats `params_file`. For that, `fake_kipa.launch.py` must write typed values under `/fake_kipa_node`: ROS lets a section with the node's name win over `/**`, which is where `launch_ros` puts plain dicts.
- **`start_px4.sh [--headless]`:**
  - Sources `env.sh` and exports the sim `PX4_PARAM_*` values, `PX4_GZ_MODEL_NAME=x500_0` and the `PX4_HOME_*` values.
  - Waits for our Gazebo world (30 s), and stops if it is not running. PX4 would otherwise start a Gazebo of its own, without pad or drone.
  - Runs `px4 -d -w <private dir> $PX4_DIR/build/px4_sitl_default/etc`, with a new `sim_runs/px4/<date>/` for every start (or `PX4_RUN_DIR`).
    - This replaces `sleep infinity | make … gz_x500` with a param reset on exit (changed 2026-12-22 on `sima`). rcS applies every `PX4_PARAM_*` with `param set`, which is saved, so `make` would leave the sim values, including `COM_RCL_EXCEPT=4`, in the PX4 tree. Ctrl-C also stops PX4 before a reset could run.
    - PX4 is not rebuilt automatically; the script says so if the binary is missing.
  - After `home set`, checks every `PX4_PARAM_*`. One that did not take (`NAV_DLL_ACT`) is set again with `px4-param set`; if it still differs, the script stops with an error. The caller can add or change params: `PX4_PARAM_MIS_TAKEOFF_ALT=10 start_px4.sh`.
  - Ctrl-C or SIGTERM stops PX4. `--headless` sets `HEADLESS=1`, which has no effect while PX4 attaches to our world.
  - Commit it executable: `git update-index --chmod=+x` (this repo has `core.filemode=false`).

- [ ] **Step 1: Write the files.**
- [ ] **Step 2: Verify.** Run three terminals: `start_world.sh … --gui`, `start_px4.sh` and `ros2 launch landing_bringup sim.launch.py`. Then in QGC take off to 10 m and switch to Offboard.

  Expected: an autonomous landing on the pad, as in Task 10 Step 3.

  Run nothing else while the sim flies. On an overloaded computer PX4's estimator misses IMU samples, and the flight looks like a controller bug. `tools/sitl_headless/check_ekf_gaps.py <log.ulg>` tells the two apart.
- [ ] **Step 3: Update `Startup.txt`'s replacement.** Write `ros2_ws/README.md` §"Run the landing sim" with these three commands plus QGC. (`Startup.txt` itself is git-ignored.)
- [ ] **Step 4: Commit** — `git commit -m "landing_bringup: one-command sim launch"`

### Task 12: Automated scenarios S1–S5c and evaluator

**Files:**

- Create:
  - `landing_bringup/scripts/test_pilot.py`, `landing_monitor.py`, `run_scenario.py`, `summarize.py`
  - `config/scenarios/{s1_nominal,s2_envelope,s3_faults,s4_gust,s5_node_kill,s5c_no_6dof}.yaml`

**Interfaces:**

- **Scenario YAML:**
  - `world`, `pad_pose`, `drone_spawn_pose` (the S1 yaw sweep uses 0, 90, 180, 270)
  - `takeoff_alt_m`, `runs`, `seed`, `timeout_s`. Run i uses `seed + i`: with one seed for all runs, every run repeats the same "random" faults, jumps and noise.
  - `fault_schedule`: flat triples `trigger_h_m kind duration_s` (kind 1 DEGRADE, 2 DROPOUT), or a list of such schedules, which the runs take in turn
  - `gust: {start_s, duration_s, force_n: [fx,fy,fz]}`
  - `kill_node_at_s`
  - `px4_params: {NAME: value}` (passed to `start_px4.sh` as `PX4_PARAM_<NAME>`; it also handles values equal to a firmware default)
  - `sensor_overrides: {...}`, written into a full copy of `landing.yaml` and passed as `params_file:=` (e.g. S5c sets `outdoor_scale: 0.4`, so 6DOF never locks above the 5 m floor)
- **`test_pilot.py`** (rclpy): wait for `home set`-equivalent (local position `xy_valid`) → send arm (400, p1=1) → `VEHICLE_CMD_NAV_TAKEOFF` (22) and wait until altitude ≥ `takeoff_alt_m − 0.5` → `DO_SET_MODE` Offboard (176, p1=1, p2=6). All with `timestamp=0`.
- **`landing_monitor.py`** (rclpy, sim time):
  - Subscribes to `/sim/truth/drone_odom`, `/sim/truth/pad_odom` (or uses `pad_pose`), `/fmu/out/vehicle_land_detected`, `/landing/state`, `/kipa_sim/fault_active` and `/fmu/in/trajectory_setpoint` (the commanded descent).
  - Writes `result.json`:

    ```json
    {outcome: landed_on_pad|landed_off_pad|exited|timeout,
     touchdown_error_m, states_visited, duration_s,
     faults: [{trigger_h_m, kind, descent_stop_s, descent_resumed, descent_m}]}
    ```
  - `touchdown_error_m` = horizontal distance from drone `base_link` to the pad centre at the first `landed`. `landed_on_pad` iff the error < 0.18 m, so that the skids are fully on the 0.75 m board at any yaw: half the board (0.375 m) minus the reach of the x500's skid corners (0.187 m). (Changed 2026-12-22 from 0.40 m, which assumed a 1 m plate; **pending team sign-off**.)
  - `faults` has one entry per injected fault (changed 2026-12-22, see S3 below).

    - **Interval:** it starts when `fault_active` turns true **while the state is TRACK**, and ends when `fault_active` turns false or the state becomes COMMIT or IDLE. `fault_active` alone is not enough: it is also true whenever the pad is simply out of view, so the normal HOMING descent from 10 m would count as a fault.
    - `trigger_h_m`, `kind`: the `fault_schedule` entry whose height is nearest to the true sensor height at the start.
    - `descent_stop_s`: time until the first setpoint that does not command a descent (`velocity[2]` ≤ 0, or NaN = position hold).
    - `descent_resumed`: true if any later setpoint in the interval commands a descent again.
    - `descent_m`: the largest true altitude loss within the interval.
- **`run_scenario.py SCENARIO.yaml --out sim_runs/<name>/`:**
  - Per run: start the world, PX4 (headless, scenario params, real time — leave `PX4_SIM_SPEED_FACTOR` unset), the launch, the monitor and the test pilot.
  - Apply the gust with `gz topic -t /world/kipa_landing/wrench/persistent -m gz.msgs.EntityWrench -p 'entity: {name: "x500_0::base_link", type: LINK}, wrench: {force: {x: FX, y: FY, z: FZ}}'` and clear it with `/wrench/clear`. **Verify this syntax** with one manual run first; if it doesn't move the drone, check `gz topic -i -t /world/kipa_landing/wrench/persistent`.
  - Kill `landing_offboard_node` at `kill_node_at_s`.
  - Tear everything down with process-group kills.
  - Save `result.json` + `ros2 bag record -o bag /falcon/pose6dof /landing/state /landing/pad_rel /fmu/out/vehicle_local_position_v1 /sim/truth/drone_odom /kipa_sim/fault_active /fmu/in/trajectory_setpoint`.
- **`summarize.py sim_runs/<name>`:** a table of outcome counts, touchdown error mean/max, and pass/fail against the matrix below.

**Pass criteria** (process.md §10; 20 runs each unless noted):

| Scenario                                                            | Pass                                                                                                                                                                                        |
| ------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| S1                                                                  | all `landed_on_pad`, touchdown error < 0.10 m                                                                                                                                             |
| S2 (12 m alt, drone spawned 9 m horizontal)                         | all `landed_on_pad`                                                                                                                                                                       |
| S3 (faults at 3.0 / 1.0 / 0.4 m, DEGRADE and DROPOUT)               | For every injected fault: reaction and altitude loss within the **S3 limits** below. Outcome ∈ {`landed_on_pad`, `exited`}                                                       |
| S4 (gust 8 N lateral for 2 s during TRACK, and again during COMMIT) | all `landed_on_pad`                                                                                                                                                                       |
| S5 (node killed at random 10–40 s)                                 | PX4 `nav_state` becomes 4 (Hold) within 1 s, no crash                                                                                                                                     |
| S5c                                                                 | outcome `exited`, minimum sensor height ≥ 4.7 m                                                                                                                                          |
| S5b (manual, documented in the README)                              | QGC virtual joystick on, `COM_RCL_EXCEPT=0`. Disconnect the joystick mid-landing → Return. Move the sticks mid-landing → Position mode takes over. Switch modes and re-engage → lands. |

**S3 limits** (changed 2026-12-22 on `sima`; **pending team sign-off**, because this loosens a pass criterion):

| Check                               | Limit                                                                                                   |
| ----------------------------------- | ------------------------------------------------------------------------------------------------------- |
| Reaction: `descent_stop_s`        | ≤ 0.10 s for DROPOUT, ≤ 0.25 s for DEGRADE                                                            |
| No new descent: `descent_resumed` | false                                                                                                   |
| Every fault happened                | a run that lands has one `faults` entry per scheduled fault; otherwise the run is invalid, not passed |
| Altitude lost: `descent_m`        | ≤ 0.30 m for a fault at 3.0 m, ≤ 0.15 m at 1.0 m, ≤ 0.05 m at 0.4 m                                  |

- **Why not the old `max_descent_while_fault_m < 0.10`:** PX4 needs ~0.10 m just to brake from the 0.8 m/s TRACK descent, so a perfect controller fails it at 3.0 m. Measured in SITL: 0.15–0.19 m lost there, with the descent command gone after 64–104 ms. The reaction check now tests what process.md §10 asks for ("never descends on bad data"); the altitude limits are strict where the ground is near.
- **Why `track_descent_max_m_s` stays 0.8:** 0.5 m/s only just met 0.10 m (0.097 m), and a slow DEGRADE would exceed it. Meeting it reliably needs ~0.3 m/s, about 8 s more per landing.
- **Scenario settings:** `sensor_overrides: {degrade_rate_per_s: 0.0}`, so that only injected faults occur, and these two schedules in turn: `3.0 1 0  1.0 2 0.5  0.4 1 0` and `3.0 2 0.5  1.0 1 0  0.4 2 0.5`.
- The limits rest on one or two faults per case plus an estimate of the slowest DEGRADE. Check them against the full 20 runs. Data: [worklog, &#34;S3 pass rule&#34;](../../sim/sima-approach-a-worklog.md#s3-pass-rule-from-three-fault-flights-2026-12-22).

- [ ] **Step 1: Write the monitor first.** Run it manually alongside Task 11's flow; `result.json` shows `landed_on_pad` with an error < 0.10.
- [ ] **Step 2: Write `test_pilot.py` and `run_scenario.py`.** Run `run_scenario.py config/scenarios/s1_nominal.yaml --runs 1` → one `result.json`.
- [ ] **Step 3: Write the remaining scenario files and `summarize.py`.** Run each scenario at its full run count; fix controller or tuning issues until every row passes. Tuning changes go into `landing.yaml` only.
- [ ] **Step 4: Write `sim_runs/README.md`** recording the pass table with date and commit (the results themselves stay out of git).
- [ ] **Step 5: Commit** — `git commit -m "landing_bringup: automated SITL scenarios and evaluator"`

### Task 13: Moving pad (S6) — M-Final phase

**Files:**

- Create: `kipa_sim/models/kipa_pad_platform/{model.config,model.sdf}`, `kipa_sim/worlds/kipa_landing_moving.sdf.in`, `config/scenarios/s6_moving.yaml`
- Modify: `bridge.yaml` (pad odometry), `landing.yaml` (`moving_pad: true` profile)

**Interfaces:**

- **`kipa_pad_platform`:**
  - A trolley-like model: link `pad_link` with `<gravity>false</gravity>` at a 0.5 m deck height. The deck is a 1.2 × 1.2 × 0.04 box, with the pad and beacons on top, origin at the top-surface centre as in `kipa_pad`.
  - Plugins:
    - `gz-sim-velocity-control-system` (command topic `/model/landing_pad/cmd_vel`, `gz.msgs.Twist`);
    - `gz-sim-odometry-publisher-system` at 250 Hz (`/model/landing_pad/odometry`).
  - This is chosen over PX4's `MovingPlatformController`: that plugin starts moving the moment the drone exists (at world load in our setup), and it cannot be stopped or steered from the scenario.
- **The scenario runner** commands the pad: `gz topic -t /model/landing_pad/cmd_vel -m gz.msgs.Twist -p 'linear: {x: V}'` when the FSM reaches SEARCH. Profiles: straight at 0.5, 1, 2 and 3 m/s; then a gentle turn (`angular: {z: 0.1}`).
- **`landing.yaml` moving profile:** `moving_pad: true`, `accel_noise: 1.0`.

- [ ] **Step 1: Model + world; verify the pad moves.** Publish `cmd_vel` → `/sim/truth/pad_odom` shows the commanded speed ±5 %, and the deck height stays at 0.5 ±0.01 m.
- [ ] **Step 2: Run S6** at each speed, 20 runs each. Pass = all `landed_on_pad`. Record the maximum passing speed in `sim_runs/README.md`.
- [ ] **Step 3: Tune** `accel_noise`, `kp`, `commit_vrel_m_s` and the latency parameter (`latency_s` in the fake, and the sensor-latency compensation in the estimator) until S6 passes at the highest speed you can reach. Rerun S1–S5c to confirm there are no regressions.
- [ ] **Step 4: Commit** — `git commit -m "sim: moving pad world and S6 scenarios"`

### Task 14: Approach B spike — PX4 ROS 2 custom mode (time-box: 2 days)

**Files:**

- Create: `docs/reviews/YYYY-MM-DD-approach-b-spike.md` (the result). The spike code lives in a separate workspace, `~/Code/ws_px4_modes`, and is **not** in this repo.

- [ ] **Step 1: Clone `https://github.com/Auterion/px4-ros2-interface-lib`** into `~/Code/ws_px4_modes/src`.
  - Check out `release/1.17` if it exists; otherwise the newest tag or branch whose README lists PX4 v1.17 support; otherwise `main`.
  - Build with the `~/Code/ws_px4` underlay (`px4_msgs` `release/1.17`).
- [ ] **Step 2: Run the library's example mode** (e.g. `examples/cpp/modes/manual`) against the Task 11 sim.
- [ ] **Step 3: Check the process.md §3 pass criteria:**
  1. It builds against our `px4_msgs`.
  2. The mode registers and appears in QGC's mode list.
  3. It can be selected and flies.
  4. Killing the node hands control back to PX4 cleanly (the vehicle holds).
- [ ] **Step 4: Write the result doc** (pass/fail per criterion, branch used, gotchas) and commit it. If it passed, the M-Final plan adds a `landing_mode` package that wraps `landing_core` exactly as `landing_offboard` does.

---

## Execution notes for a human following this plan

- **Order:** Tasks 1→2→3→4→5→6 need no simulator. Tasks 7–9 need Gazebo. Tasks 10–12 need the full stack. Two people can split this as (3–6) and (7–9) after Task 2, then join at Task 10.
- **When a test fails,** fix the code, not the test values. The values come from measured data (fact-check §6) or process.md decisions. If a value looks wrong, raise it with the team before changing it.
- **Outdoor data:** when the outdoor characterisation logs arrive (process.md §9), update the `SensorModelConfig` defaults and the `fake_kipa_node` section of `landing.yaml` together (ranges, σ-vs-distance, relocalize time) and rerun Task 9 Step 4 and Task 12.
