> **SUPERSEDED (2026-12-03)** by [`process.md`](../../process.md). Kept for reference only. Why: [docs/reviews/2026-12-03-fact-check-process-and-review.md](../reviews/2026-12-03-fact-check-process-and-review.md).

# End-to-End Guide: Sixdof Kipa Simulation (Gazebo + ROS 2 + PX4 SITL + QGC) to Raspberry Pi 5 Flight Execution

This document covers:

1. **SDK Version Mismatch Analysis & Recommended Changes** (what must be fixed before building the simulation and flight stack).
2. **Empirical System Parameters** extracted from `Raw/falcon_log.bin`, `Raw/raw_csv/*.csv`, `gecgoatest1.plan`, and the Sixdof datasheets.
3. **Complete Simulation Pipeline** (`.bin` replay $\to$ Gazebo + Simulated Kipa Node $\to$ PX4 SITL + QGroundControl closed-loop precision landing).
4. **Onboard Hardware Integration & Flight Execution** on a **Raspberry Pi 5** mounted on the drone.

---

## Part 0: SDK Review, Version Mismatch Recommendation & Required Changes

### 0.1 The Version Mismatch Problem

Currently, the repository contains two incompatible generations of the Sixdof software stack:

| Component in Repo                        | Path                                   | Target SDK Version          | Key Characteristics & Issues                                                                                                                                                                                                                                                                                                                                                                                                                     |
| ---------------------------------------- | -------------------------------------- | --------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| **Standalone Falcon SDK**          | `SDK/sixdof_falcon_2026_03_08/`      | **v2.0.1** (Mar 2026) | Has precompiled shared libraries for **all platforms** (`bin/ubuntu/libSdsFalcon.so` for `x86_64` PC and `bin/rpi64/libSdsFalcon.so` for `aarch64` Raspberry Pi 5). Runs **6DOF (`Pose6Dof`) and `RelativeAngle` simultaneously**. Includes native `.bin` `DataPlayback` (`RECORD` & `PLAYBACK`). Removed `RelativeBeacon`, `TrackingMode`, `NetworkAdvancedConfig`, and config-level `ShutterSettings`. |
| **ROS 2 Wrapper (`falcon_pkg`)** | `SDK/sixdof_ros2_falcon_2025_04_23/` | **v1.7.0** (Nov 2024) | Bundles an outdated `SdsFalcon.h` header, **missing `libSdsFalcon.so` completely** (`lib/` folder does not exist), uses removed v1.7 APIs (`initializeNetwork`, `initialize6Dof`, `initializeRelativeBeacon`, `setTrackingMode`), and has CMake and C++ memory/lifecycle bugs.                                                                                                                                               |
| **MAVSDK Examples**                | `Others/mavsdk_examples_2025_01_20/` | **v1.7.0**            | Written for older MAVSDK + v1.7 `RelativeBeacon` mode; contains serious bugs (out-of-bounds `Eigen::Matrix4d` writes, missing `switch` `break` statements, inverted timer math, and 100% CPU spin loops).                                                                                                                                                                                                                                |

### 0.2 Recommendation: Standardize 100% on SDK v2.0.1 + ROS 2 (`uXRCE-DDS`)

**Opinion & Recommendation:** Do **not** look for an old v1.7.0 `.so` binary and do **not** use the legacy `Others/mavsdk_examples_2025_01_20` code. Instead, **upgrade `falcon_pkg` to wrap SDK v2.0.1** and communicate with PX4 exclusively via **ROS 2 Jazzy + `px4_msgs` + `MicroXRCEAgent`**.

**Why this is the best engineering choice for your project:**

1. **Raspberry Pi 5 + PC Compatibility Out of the Box**: `SDK/sixdof_falcon_2026_03_08/bin/rpi64/libSdsFalcon.so` is a clean 64-bit `ARM aarch64` shared library depending only on standard Linux libraries (`libc`, `libstdc++`, `libm`, `libpthread`, `libdl`), and `bin/ubuntu/libSdsFalcon.so` runs natively inside your `px4` Distrobox container on PC.
2. **Simultaneous Far-Field + Near-Field Tracking**: In v1.7.0, switching from `RelativeAngle` (high-altitude homing) to `Sixdof` (precision landing) required a mode-switch service call, creating a blind transition window. In **v2.0.1**, both `RelativeAngleCollection` and `Pose6Dof` stream **simultaneously at up to 400 Hz** after a single `initialize()` + `start()`. Your landing controller can track the long-range beacon via relative angles while waiting for `Pose6Dof.valid` to lock seamlessly as the drone descends into 6DOF range.
3. **Native `.bin` Flight Recording & Replay**: Your `Raw/falcon_log.bin` file is already in v2.x `DataPlayback` format. Upgrading `falcon_pkg` to v2.0.1 lets your ROS 2 driver replay `.bin` files directly into ROS 2 topics on your laptop **and** record every real flight on the Pi 5 (`DataPlaybackMode::RECORD`) for post-flight debugging.
4. **Unified Sim-to-Real Architecture**: Your simulation already uses `Gazebo <-> PX4 SITL <-> MicroXRCEAgent <-> ROS 2 Jazzy` (`Startup.txt`). Running the exact same ROS 2 `precision_landing` node + `MicroXRCEAgent` on the Raspberry Pi 5 means **zero controller code changes** between Gazebo and real flight.

---

### 0.3 Required Changes to `falcon_pkg` Before Proceeding

Before writing the simulation and landing nodes, separate the interfaces from the hardware driver (so simulation machines don't even need `libSdsFalcon.so` to build messages) or update `falcon_pkg` directly with these fixes:

#### 1. Split Custom Interfaces into `falcon_interfaces` (Recommended)

Create a pure interface package `falcon_interfaces` containing only `.msg` and `.srv` files, and keep `falcon_pkg` for the C++ hardware wrapper node.

- **Why**: Both `kipa_gz_sim` (Gazebo fake sensor) and `precision_landing` (flight controller node) only depend on `falcon_interfaces` + `px4_msgs`. Teammates working on control algorithms can build and simulate without linking proprietary `libSdsFalcon.so`.

#### 2. Update `.msg` and `.srv` Definitions to Match SDK v2.0.1 + Add Timestamps

- **Add `std_msgs/Header header`** (with `stamp` and `frame_id`) to `Pose6Dof.msg`, `RelativeAngleCollection.msg`, `FieldOfViewReport.msg`, and `Heartbeat.msg`.
  - *Why*: Current `falcon_pkg` messages have **no timestamps**. At 400 Hz, your landing controller and PX4's EKF2 (`/fmu/in/vehicle_visual_odometry`) **must** know the exact measurement timestamp and detect stale data (`> 100 ms` old).
- **Remove v1.7-only files**:
  - Delete `PoseRelativeBeacon.msg`, `PoseRelativeBeaconCollection.msg`, `ConfigRelativeBeacon.msg`, `ConfigRelativeAngle.msg`, `ShutterSettings.msg`, `NetworkAdvancedConfig.msg`.
  - Delete `InitializeRelativeBeacon.srv`, `InitializeRelativeAngle.srv`, `InitializeNetworkAdvanced.srv`, `SetTrackingMode.srv`.
- **Update remaining messages/services for v2.0.1**:
  - `NetworkConfig.msg`: `uint16 sensor_id`, `string sensor_network_name`, `string sensor_ip`, `uint16 udp_read_port`.
  - `DataPlaybackSettings.msg` *(new)*: `uint8 mode` (`1=NONE`, `2=RECORD`, `3=PLAYBACK`), `string path`.
  - `Config.msg`: `NetworkConfig network_config`, `Beacon[] map`, `GyroOffset[] gyro_calibration`, `bool skip_gyro_calibration`, `bool no_gyro_mode`.
  - `Heartbeat.msg`: `Header header`, `bool sensor_communication_ok`, `string current_tracking_state` (`Initializing`, `Running`, `Error`).
  - Replace `InitializeNetwork.srv` + `Initialize6Dof.srv` with `Initialize.srv` (takes `Config` + `DataPlaybackSettings`, returns `bool success`), `Start.srv`, and `Stop.srv`.

#### 3. Fix `CMakeLists.txt` Build & Packaging Bugs in `falcon_pkg`

- **Fix compiler warning typos** on line 4:
  - Change `CMAKE_COMPILER_IS_GNUXX` $\to$ `CMAKE_COMPILER_IS_GNUCXX` and `CMAKE_CXXX_COMPILER_ID` $\to$ `CMAKE_CXX_COMPILER_ID`.
- **Auto-detect CPU architecture (`x86_64` vs `aarch64`) for `libSdsFalcon.so`**:
  ```cmake
  if(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
    set(FALCON_PLATFORM "ubuntu")
  elseif(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
    set(FALCON_PLATFORM "rpi64")
  else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
  endif()
  ```
- **Fix runtime linking (`RPATH` + `install()`)**:
  - Remove `set(ENV{LD_LIBRARY_PATH} ...)` (setting `ENV` in CMake only affects configure time, not runtime).
  - Install `libSdsFalcon.so` into `install/falcon_pkg/lib/` via `install(FILES ... DESTINATION lib)` and set `set_target_properties(falcon_manager_node PROPERTIES INSTALL_RPATH "$ORIGIN;$ORIGIN/..")` so `ros2 run` and `ros2 launch` find `libSdsFalcon.so` automatically on both PC and Pi 5.

#### 4. Fix C++ Bugs & Add Auto-Start Parameters in `falcon_manager_node`

- **Fix shutdown use-after-free crash**: In `falcon_manager_node.hpp`, `falconManager_` is currently declared *before* the `rclcpp::Publisher` members, meaning publishers are destroyed *before* `falconManager_` stops its internal 400 Hz callback threads. Declare `falconManager_` **last**, and add a `~FalconManagerNode()` destructor that calls `falconManager_->stop()`, removes callbacks, and resets `falconManager_` cleanly.
- **Fix duplicate map/calibration bug**: Use local `Sds::Falcon::Config` objects inside initialization instead of mutating persistent class member vectors without `.clear()`.
- **Guard callbacks**: Check `if (!rclcpp::ok()) return;` inside SDK callbacks before publishing.
- **Add ROS 2 Parameters for autonomous startup**: Declare parameters (`sensor_id`, `sensor_network_name`, `sensor_ip`, `map_file`, `playback_mode`, `playback_path`, `auto_start`) so launching `falcon_manager_launch.py` on the Raspberry Pi 5 initializes the Kipa sensor and starts streaming `/falcon/sixdof` and `/falcon/relative_angle` automatically on boot without manual service calls.

---

## Part 1: Empirical System Specifications (Extracted from `.bin`, CSVs & Datasheets)

Your Gazebo simulation should not use arbitrary numbers—it should directly model the hardware and real pairing data already captured in this repo.

### 1.1 Exact Beacon Pad Map Extracted from `Raw/falcon_log.bin`

Decoding the configuration packets inside `Raw/falcon_log.bin` (offsets `9840–10160`) and cross-checking `Raw/raw_csv/relative_angles.csv` and `status_messages.csv` reveals your physical setup:

#### Configured 6DOF Map (6 Small 0.7W IR LEDs on a `0.60 m × 0.60 m` Pad Grid)

All 6 mapped beacons lie on the pad plane `y_map = 0.000 m`:

|      Beacon ID | Hex ID     | `x_map` (m) | `y_map` (m) | `z_map` (m) | Role               |
| -------------: | ---------- | ------------: | ------------: | ------------: | ------------------ |
| **1665** | `0x0681` |    `-0.300` |     `0.000` |    `+0.300` | Left-Front corner  |
| **1678** | `0x068e` |    `-0.300` |     `0.000` |     `0.000` | Left-Center edge   |
| **1672** | `0x0688` |    `-0.300` |     `0.000` |    `-0.300` | Left-Rear corner   |
| **1664** | `0x0680` |    `+0.300` |     `0.000` |    `+0.300` | Right-Front corner |
| **1671** | `0x0687` |    `+0.300` |     `0.000` |     `0.000` | Right-Center edge  |
| **1677** | `0x068d` |    `+0.300` |     `0.000` |    `-0.300` | Right-Rear corner  |

#### 7th Observed Beacon: ID `1668` (`0x0684`) — 100W High-Power LED (Top-Centre)

- **Hardware & Placement**: Beacon `1668` is the **100W high-power IR LED** mounted at the **top-centre position** of the pad (`x_map = 0.000 m`, `y_map = 0.000 m`, `z_map = +0.300 m`, midway between `1665` and `1664`).
- **Observed Behavior in `.bin` Log**: Appears `25,848` times in `relative_angles.csv` with a much wider pixel peak (`width` up to `10.92 px` vs `< 1.35 px` for the 6 small LEDs) and triggered `Unknown coded beacon observed ( 6 8 4)` during 6DOF relocalization because `0x0684 = 1668` was **excluded** from the 6DOF small-LED map.
- **How to use this in Simulation & Flight**:
  - Per `Sixdof Falcon User Guide.pdf` (§4.1: *"If using a high powered beacon, do not include it in the map"*), keep `1668` **out** of the 6DOF map and track `beacon_id == 1668` on `/falcon/relative_angle` for long-range high-altitude homing (`> 6 m` up to `40–100 m`).
  - Because `1668` sits at the **top-centre edge** (`z_map = +0.300 m`) rather than `(0, 0, 0)`, it pulls the drone slightly toward the top-centre edge during `COARSE_HOMING_ANGLE`, which is small (`0.30 m`) compared to the Kipa `±60°` FoV at `5–6 m` altitude (`> 8.6 m` radius)—so all 6 small LEDs will still be inside the FoV when `Pose6Dof.valid` locks and centers the drone on `(0, 0, 0)`.

### 1.2 Sensor & Beacon Physics Parameters for Gazebo Simulation

From the Kipa datasheet (`dcad42_85e67a95c0ac4a7984361da4113817a0.pdf`), beacon range plots (`Photos/`), and empirical statistics from `pose_6dof.csv`:

| Parameter                                            | Value                                                                                     | Source                                             |
| ---------------------------------------------------- | ----------------------------------------------------------------------------------------- | -------------------------------------------------- |
| **Output Rate**                                | `400 Hz` (`2.5 ms` period; `~348 Hz` effective in `.bin`)                         | Kipa Datasheet & `pose_6dof.csv`                 |
| **Capture Latency**                            | `< 2.0 ms` (model as 1 frame / `2.5 ms` delay in sim)                                 | Kipa Datasheet                                     |
| **Kipa Field of View (FoV)**                   | `120° × 120°` (`±60°` cone around sensor `+y` optical axis)                    | Kipa Datasheet & `SdsFalcon.h`                   |
| **Angular Accuracy**                           | `< 0.5°` (`~0.0087 rad`) across `120°` FoV                                        | Kipa Datasheet                                     |
| **Small LED Range (0.7W Basalt-D)**            | `0.15 m` min to `8.0 m` max indoors (`~5.5 m` outdoors in sun), `±80°` emission | `Screenshot 2026-10-10 232210.png`               |
| **Med/High LED Range**                         | `0.40 m – 16.3 m` (1.5W Shale 2A) / `up to 40–100 m` (100W LED, `±65°`)         | `Screenshot 232136.png` & `232114.png`         |
| **6DOF Lock Condition**                        | At least **3 non-collinear mapped beacons** simultaneously inside FoV & range       | `DevFeatures.h` (`localization_features = 3`)  |
| **Empirical 6DOF Position Noise ($\sigma$)** | Median `(1.5 cm, 2.2 cm, 2.8 cm)`, 95th-pct `(4.6 cm, 6.0 cm, 5.1 cm)` at `~1 m`    | Extracted from `pose_6dof.csv` (`sqrt(var_*)`) |
| **Empirical 6DOF Attitude Noise ($\sigma$)** | Median `(0.39°, 0.39°, 0.32°)`; 95th-pct `(1.43°, 0.71°, 1.50°)`                | Extracted from `pose_6dof.csv`                   |
| **Test Site Geofence & Home**                  | Home `15.42734419°N, 73.9815321°E, 121 m` (GEC Goa polygon geofence)                  | `gecgoatest1.plan`                               |

### 1.3 Coordinate Frame Definitions (Critical — Avoid Sign Errors!)

Four coordinate frames interact in this system. Every transform must be explicitly defined and unit-tested:

1. **Gazebo World Frame (`ENU`)**: `+X` East, `+Y` North, `+Z` Up.
2. **PX4 Local & Body Frames (`NED` / `FRD`)**:
   - World `NED`: `+X` North, `+Y` East, `+Z` Down (`/fmu/out/vehicle_local_position_v1`, `/fmu/in/trajectory_setpoint`).
   - Drone Body `FRD`: `+X` Forward (nose), `+Y` Right, `+Z` Down (belly).
3. **Kipa Sensor Frame (`S`)** (per `SdsFalcon.h` §Coordinate Systems):
   - `+x_s`: Right of sensor
   - `+y_s`: **Out of sensor optical window** (pointing **Down** when mounted on the drone's belly looking at the ground!)
   - `+z_s`: Completes right-handed frame (`+x_s × +y_s = +z_s`).
   - Therefore, if Kipa is mounted on the belly facing straight down (`+y_s = +Z_FRD` Down) with sensor `+x_s` aligned with drone `+Y_FRD` Right, then `+z_s` points along **`-X_FRD` (Rear)** — OR if rotated `90°` as in `DroneSixdofHover.cpp`:
     $$
     R_{\text{FRD} \leftarrow S} = \begin{bmatrix} 0 & 0 & 1 \\ 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}
     $$

     *(Verify physical mounting orientation on your X500 frame and publish it via a ROS 2 `tf2_ros` `static_transform_publisher` from `base_link` to `kipa_link` so both simulation and hardware use the exact same mounting matrix + lever-arm translation $[t_x, t_y, t_z]^T$!)*
4. **Beacon Pad Map Frame (`M`)**:
   - Defined by your beacon coordinates in Section 1.1 (`y_map = 0` on pad surface; during your `.bin` recording with the sensor ~1 m above the pad, `Pose6Dof.y` was `-0.93 m` to `-1.50 m`, meaning **`-y_map` points Up above the pad** and **`+y_map` points Down into the ground**).
   - `Pose6Dof` gives the pose of the **sensor with respect to the map** ($T_{M \leftarrow S}$). Inverting it ($T_{S \leftarrow M} = T_{M \leftarrow S}^{-1}$) gives the landing pad center relative to the sensor!

---

## Part 2: Recommended Workspace & Repository Structure

Integrate your custom packages cleanly alongside `ws_px4` (`Startup.txt`):

```text
autonomousdrone_project/
├── process.md
├── Startup.txt
├── gecgoatest1.plan
├── Raw/
│   ├── falcon_log.bin
│   └── raw_csv/
├── SDK/
│   └── sixdof_falcon_2026_03_08/          # Source of v2.0.1 headers & ubuntu/rpi64 .so
└── ros2_ws/                               # Symlink or build together with ~/Code/ws_px4
    └── src/
        ├── falcon_interfaces/             # ROS 2 .msg and .srv definitions (zero SDK dependency)
        ├── falcon_pkg/                    # Upgraded v2.0.1 C++ driver (PC replay + Pi 5 live flight)
        ├── kipa_gz_sim/                   # Gazebo landing pad model/world + fake_kipa_node
        └── precision_landing/             # Offboard FSM controller + coordinate transforms + launch files
```

```mermaid
flowchart LR
    subgraph SIM["Simulation Mode (Laptop / Distrobox)"]
        GZ["Gazebo (x500 + Pad)"] -->|Ground Truth Pose| FK["kipa_gz_sim (fake_kipa_node)"]
        GZ <--> PX4_SITL["PX4 SITL"]
        PX4_SITL <--> XRCE_SIM["MicroXRCEAgent (UDP 8888)"]
    end

    subgraph HW["Flight Mode (Raspberry Pi 5 on Drone)"]
        KIPA["Real Kipa Sensor + IR Beacons"] -->|Ethernet UDP| FP["falcon_pkg (falcon_manager_node)"]
        PIX["Pixhawk Flight Controller"] <-->|UART 921600| XRCE_HW["MicroXRCEAgent (Serial)"]
    end

    FK -.->|/falcon/sixdof & /falcon/relative_angle| PL["precision_landing (Offboard FSM Node)"]
    FP ==>|/falcon/sixdof & /falcon/relative_angle| PL
    PL <==>|/fmu/in/* & /fmu/out/*| XRCE_SIM
    PL <==>|/fmu/in/* & /fmu/out/*| XRCE_HW
```

---

## Part 3: Step-by-Step Simulation Pipeline

### Phase 1: Replay `Raw/falcon_log.bin` in ROS 2 (Zero-Risk Interface & Transform Verification)

Before closing the loop in Gazebo, verify `falcon_pkg` v2.0.1 and your coordinate transforms using your real recorded sensor log:

1. Build `falcon_interfaces` and upgraded `falcon_pkg` inside your `px4` Distrobox container (`colcon build`).
2. Launch `falcon_manager_node` with `playback_mode:=PLAYBACK` and `playback_path:=/home/vaibhav/Code/autonomousdrone_project/Raw/falcon_log.bin`.
3. Verify topics in ROS 2:
   - `ros2 topic hz /falcon/sixdof` ($\approx 350\text{–}400\text{ Hz}$)
   - `ros2 topic echo /falcon/relative_angle --once` (confirm IDs `1664..1678`)
   - `ros2 topic echo /falcon/heartbeat`
4. Visualize in `rviz2`: Broadcast `map -> kipa_link` from `/falcon/sixdof` and verify that moving the sensor in the recording moves the 3D axes smoothly above the `0.6 m × 0.6 m` beacon grid, and inspect how your filter handles the 1 relocalization dropout in `falcon_log.bin`.

---

### Phase 2: Gazebo World & Simulated Kipa Sensor (`kipa_gz_sim`)

#### Step 2.1: Create the Landing Pad & Custom Gazebo World

1. **Landing Pad SDF Model (`landing_pad/model.sdf`)**:
   - Create a flat `1.0 m × 1.0 m × 0.05 m` visual/collision platform in Gazebo with visual markers at the exact 6 small LED positions (`±0.30 m, 0, 0 / ±0.30 m`) and the **100W homing beacon `1668` at the top-centre position** (`0.00 m, 0.00 m, +0.30 m` in pad map frame).
   - *(Optional upgrade for dynamic landing research)*: Attach a prismatic/sinusoidal velocity plugin so you can later test landing on a moving USV/vehicle platform (matching your `Research_Papers/`).
2. **Set World GPS Origin to Match `gecgoatest1.plan`**:
   - In your world `.sdf` `<spherical_coordinates>`, set:
     - `latitude_deg`: `15.42734419`
     - `longitude_deg`: `73.9815321`
     - `elevation`: `121.0`
   - Spawn the `landing_pad` model at a known offset (e.g. `(5.0, 5.0, 0.0)` in Gazebo ENU) from the drone takeoff point so the drone must fly horizontally, acquire the beacon, align, and land—all inside your `gecgoatest1.plan` QGroundControl geofence!
3. **Create `kipa_gz_sim` Package & Bridge Gazebo Ground Truth to ROS 2**:
   - Create `ros2_ws/src/kipa_gz_sim` depending on `rclcpp` (recommended for 400 Hz timing, or `rclpy`), `tf2_msgs` / `geometry_msgs`, `ros_gz_bridge`, and `falcon_interfaces`.
   - Enable `use_sim_time: true` on `fake_kipa_node` so all message `header.stamp` values use Gazebo simulation time (`/clock`) instead of wall-clock time.
   - Run `ros_gz_bridge` `parameter_bridge` to expose Gazebo simulation clock and dynamic poses into ROS 2:
     - `/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock`
     - `/world/<world_name>/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V`

#### Step 2.2: Implement `fake_kipa_node` Physics & Optical Model

`fake_kipa_node` loads the 7-beacon YAML layout (Section 1.1), subscribes to `/world/<world_name>/dynamic_pose/info` to extract the true Gazebo `ENU` poses of `x500_0` ($T_{W \leftarrow \text{drone}}$) and `landing_pad` ($T_{W \leftarrow \text{pad}}$), runs on a **400 Hz** (`2.5 ms`) timer, and publishes `/falcon/sixdof`, `/falcon/relative_angle`, `/falcon/field_of_view_report`, and `/falcon/heartbeat`:

1. **Compute Exact Relative Geometry**:
   - Compute the sensor pose in the pad map frame using the static mount transform $T_{\text{drone} \leftarrow S}$:
     $$
     T_{M \leftarrow S} = T_{M \leftarrow \text{pad}} \cdot T_{W \leftarrow \text{pad}}^{-1} \cdot T_{W \leftarrow \text{drone}} \cdot T_{\text{drone} \leftarrow S}
     $$
   - Invert ($T_{S \leftarrow M} = T_{M \leftarrow S}^{-1}$) to transform each beacon $i \in \{1664, 1665, 1671, 1672, 1677, 1678, 1668\}$ into the Kipa sensor frame: $\mathbf{p}_i^S = [x_i, y_i, z_i]^T$.
   - Distance $d_i = \|\mathbf{p}_i^S\|$. Sensor incidence angle $\theta_{s,i} = \arccos(y_i / d_i)$ (angle from Kipa `+y_s` optical axis). Beacon emission angle $\theta_{b,i}$ = angle from pad upward normal.
2. **Apply Hardware Visibility Gates (from Datasheets & `Photos/`)**:
   - Check that the beacon is **in front of the sensor** ($y_i > 0$) and inside the Kipa `120° × 120°` FoV cone: $|\operatorname{atan2}(x_i, y_i)| \le 60^\circ$ and $|\operatorname{atan2}(z_i, y_i)| \le 60^\circ$.
   - Check beacon range & emission cone:
     - Small 0.7W beacons (`1664..1678`): $0.15\text{ m} \le d_i \le d_{\max}(\theta_{b,i}, \theta_{s,i})$ (where $d_{\max} = 8.0\text{ m}$ indoors / $5.5\text{ m}$ outdoors, $\theta_{b,i} \le 80^\circ$).
     - Top-centre 100W homing beacon (`1668` at `(0.000, 0.000, +0.300)`): $0.40\text{ m} \le d_i \le 40.0\text{–}100.0\text{ m}$, $\theta_{b,i} \le 65^\circ$.
   - Assign `sensor_count` (`3` if $\theta_{s,i} < 45^\circ$, `2` if $45^\circ\text{–}55^\circ$, `1` if $55^\circ\text{–}60^\circ$) for `/falcon/field_of_view_report`.
3. **Synthesize `/falcon/relative_angle`**:
   - For every visible beacon $i$ (including `1668`):

     $$
     x_{\text{angle}} = \arctan2(x_i, y_i) + \mathcal{N}(0, \sigma_\theta^2), \qquad z_{\text{angle}} = \arctan2(z_i, y_i) + \mathcal{N}(0, \sigma_\theta^2)
     $$

     with $\sigma_\theta \approx 0.003\text{ rad}$ (`~0.17°`), and:
     $$
     \text{intensity}_i = \frac{I_{0,i} \cos(\theta_{b,i})\cos(\theta_{s,i})}{d_i^2}, \qquad \text{width}_i = \frac{W_{0,i}}{d_i}
     $$

     calibrated to match `relative_angles.csv` (`I_0 ≈ 110` for small LEDs, `W_0 ≈ 0.06` for small LEDs vs `W_0 ≈ 5.0` for `1668`).
4. **Synthesize `/falcon/sixdof` (P3P Visibility + Distance-Scaled Noise) & `/falcon/heartbeat`**:
   - Count how many of the **6 mapped beacons** (`1664..1678`, **excluding `1668`**) have `sensor_count >= 2` (or $\ge 3$ visible).
   - **If `< 3` mapped beacons are visible** (or beacons are nearly collinear, or $d < 0.15\text{ m}$): publish `Pose6Dof` with `valid = false`! *(This forces your landing controller to handle close-ground blind spots $<0.15\text{ m}$ and FoV loss realistically!)*
   - **If `>= 3` mapped beacons are visible**: compute true $T_{M \leftarrow S}$, add zero-mean Gaussian noise scaled with $(d / 1.0\text{ m})^2$ using the empirical `pose_6dof.csv` baseline ($\sigma_{x,y,z} = [0.015, 0.022, 0.028]\text{ m} \cdot \max(1, (d/1.0)^2)$, $\sigma_{h,p,r} \approx 0.0068\text{ rad} \cdot \max(1, d/1.0)$), populate `var_* = sigma^2`, buffer by 1 tick (`2.5 ms`) for latency realism, and publish `valid = true`.
   - Publish `/falcon/heartbeat` at **1 Hz** with `sensor_communication_ok = true` and `current_tracking_state = "Running"`.

#### Step 2.3: `fake_kipa_node` Sanity Checks Before Closing the Loop

Verify `fake_kipa_node` in open loop before letting `precision_landing` command PX4:
1. **Static Hover Check**: Place/hover `x500_0` at `(0, 0, 1.0)` above the pad $\to$ confirm `/falcon/sixdof` outputs `y ≈ -1.0 m` with `valid = true` and `var_x..var_z` matching `pose_6dof.csv`.
2. **Altitude Sweep Check (`0.10 m -> 15.0 m`)**:
   - `< 0.15 m`: `Pose6Dof.valid == false` (close-range blind zone).
   - `0.25 m – 6.0 m`: all 6 small LEDs visible, `Pose6Dof.valid == true`.
   - `> 8.0 m`: small LEDs drop out (`Pose6Dof.valid == false`), while `1668` continues streaming on `/falcon/relative_angle`.
3. **Frame Sign Check**: Move `x500_0` `1 m` North in Gazebo $\to$ confirm the inverted target vector points `1 m` South back toward the pad.

---

### Phase 3: PX4 SITL + QGroundControl + Closed-Loop Landing Controller (`precision_landing`)

#### Step 3.1: PX4 Integration Strategy — Setpoint Servoing vs. External Vision Fusion

You have two ways to use Kipa data with PX4:

1. **Recommended Primary Approach (Outdoor GPS + Baro/Rangefinder + Kipa Target Servoing)**:
   - Leave PX4 EKF2 running its normal GPS + IMU + Barometer fusion (`EKF2_HGT_REF` = Baro/Rangefinder, `EKF2_GPS_CTRL = 7`).
   - Convert the Kipa-measured relative vector from drone to pad into **velocity setpoints in PX4 Local NED** (`/fmu/in/trajectory_setpoint`), and command PX4 in Offboard Velocity mode.
   - *Why*: Because velocity errors are computed **purely relative to the pad** in body/heading-aligned coordinates, slow GPS drift cancels out completely, and losing Kipa lock at `15 m` altitude never corrupts PX4's EKF attitude/position estimate!
2. **Optional Indoor GPS-Denied Mode (`/fmu/in/vehicle_visual_odometry`)**:
   - Only if flying indoors with GPS disabled: transform `Pose6Dof` into NED and publish `px4_msgs/msg/VehicleOdometry` to `/fmu/in/vehicle_visual_odometry` (`EKF2_EV_CTRL = 11`). Do **not** enable this outdoors without a continuous vision lock everywhere in the flight envelope.

#### Step 3.2: Precision Landing Finite State Machine (FSM)

```mermaid
stateDiagram-v2
    [*] --> PREFLIGHT
    PREFLIGHT --> TAKEOFF_AND_APPROACH : Armed & Offboard Heartbeat Ready
    TAKEOFF_AND_APPROACH --> SEARCH_PAD : Reached Pad Vicinity (10-15m Alt)
    SEARCH_PAD --> COARSE_HOMING_ANGLE : Beacon 1668 Detected in /falcon/relative_angle
    COARSE_HOMING_ANGLE --> PRECISION_ALIGN_6DOF : Pose6Dof.valid == true (>=3 Small LEDs)
    PRECISION_ALIGN_6DOF --> FINAL_DESCENT_6DOF : Horiz Err < 0.10m & Yaw Err < 5 deg
    FINAL_DESCENT_6DOF --> BLIND_FLARE_LAND : Alt <= 0.30m (Above 0.15m Min Sensor Dist!)
    BLIND_FLARE_LAND --> DISARMED : vehicle_land_detected.landed == true

    COARSE_HOMING_ANGLE --> RECOVERY_HOLD_CLIMB : Beacon Lost > 0.5s
    PRECISION_ALIGN_6DOF --> COARSE_HOMING_ANGLE : 6DOF Lost, Beacon 1668 Still Visible
    PRECISION_ALIGN_6DOF --> RECOVERY_HOLD_CLIMB : All Beacons Lost > 0.5s
    FINAL_DESCENT_6DOF --> RECOVERY_HOLD_CLIMB : 6DOF Lost Above 0.40m
    RECOVERY_HOLD_CLIMB --> COARSE_HOMING_ANGLE : Beacon Re-acquired
    RECOVERY_HOLD_CLIMB --> PX4_FAILSAFE_RTL : Timeout > 3.0s
```

**Critical Implementation Rules for `precision_landing` Node:**

1. **PX4 Offboard Heartbeat Requirement**: PX4 requires `/fmu/in/offboard_control_mode` (`position=false, velocity=true`) + `/fmu/in/trajectory_setpoint` to be streamed continuously at **$\ge 20\text{ Hz}$ (use `50 Hz`)** for at least `0.5–1.0 s` *before* sending `VEHICLE_CMD_DO_SET_MODE` to enter Offboard mode, and continuously thereafter.
2. **QoS Profile Match (`px4_msgs`)**: Subscriptions to `/fmu/out/*` **must** use `rclcpp::SensorDataQoS()` (`BEST_EFFORT`, `VOLATILE`), otherwise ROS 2 Jazzy will silently receive zero messages from `MicroXRCEAgent`!
3. **Attitude-Compensated `COARSE_HOMING_ANGLE` (`15 m -> 4 m`)**:
   - When the drone pitches or rolls to accelerate, a body-fixed downward Kipa sensor tilts, shifting `x_angle` and `z_angle` even when directly over the pad!
   - Compensate angles using drone roll ($\phi$) and pitch ($\theta$) from `/fmu/out/vehicle_attitude` (or rotate the unit bearing ray $\mathbf{u}^S = [\tan(x_{\text{angle}}), 1, \tan(z_{\text{angle}})]^T / \|\cdot\|$ by $R_{\text{NED} \leftarrow \text{FRD}} R_{\text{FRD} \leftarrow S}$ into a level NED frame!) before feeding into your horizontal PID velocity controller.
4. **4-Axis `PRECISION_ALIGN_6DOF` & Cone-Constrained `FINAL_DESCENT_6DOF` (`4 m -> 0.30 m`)**:
   - Invert $T_{M \leftarrow S}$ from `/falcon/sixdof`, apply the Kipa-to-CG lever arm, and compute pad-relative horizontal error $(e_N, e_E)$, height above pad $h$, and yaw error $e_\psi$.
   - Enforce a **descent-cone gate**: only command downward velocity $v_D > 0$ when $\sqrt{e_N^2 + e_E^2} < \max(0.08\text{ m},\; 0.20 \cdot h)$. If a wind gust pushes the drone outside this cone, pause descent ($v_D = 0$) while re-centering horizontally!
5. **Close-Range Sensor Blind-Spot Handoff (`<= 0.30 m`)**:
   - Remember from `Screenshot 2026-10-10 232210.png`: Basalt-D small LEDs have a **minimum distance of `0.15 m`**, and at `< 0.25 m` a `120°` FoV cone only sees a radius of $0.25 \tan(60^\circ) = 0.43\text{ m}$, so corner beacons at `(±0.30, ±0.30)` (`0.424 m` radius!) leave the FoV right before touchdown!
   - **Solution**: Either recess the Kipa sensor `10–15 cm` up inside the landing gear, shrink 1–2 inner beacons closer to `(±0.12 m, ±0.12 m)`, **and** at $h \le 0.30\text{ m}$ (once centered with horizontal speed $< 0.08\text{ m/s}$) transition to `BLIND_FLARE_LAND` (commanding `VEHICLE_CMD_NAV_LAND` or fixed gentle vertical descent `v_D = +0.25 m/s` with `v_N = v_E = 0` until `vehicle_land_detected.landed == true`).

#### Step 3.3: Full 4-Terminal Simulation Startup Workflow

Building directly on `Startup.txt`:

1. **Host**: Launch `./QGroundControl*.AppImage`, load `gecgoatest1.plan`, and upload the GEC Goa geofence to PX4 SITL.
2. **Container Terminal 1 (XRCE-DDS Agent)**:
   ```bash
   distrobox enter px4
   MicroXRCEAgent udp4 -p 8888
   ```
3. **Container Terminal 2 (PX4 SITL + Gazebo Landing Pad World)**:
   ```bash
   distrobox enter px4
   cd ~/Code/PX4-Autopilot
   make px4_sitl gz_x500
   ```
4. **Container Terminal 3 (Simulated Kipa + ROS-Gazebo Bridge)**:
   ```bash
   distrobox enter px4
   source /opt/ros/jazzy/setup.zsh && source ~/Code/ws_px4/install/setup.zsh
   ros2 launch kipa_gz_sim sim_kipa.launch.py
   ```
5. **Container Terminal 4 (Precision Landing Controller + RViz/PlotJuggler)**:
   ```bash
   distrobox enter px4
   source /opt/ros/jazzy/setup.zsh && source ~/Code/ws_px4/install/setup.zsh
   ros2 launch precision_landing landing.launch.py
   ```

### Phase 4: Simulation Validation Matrix (Before Touching Hardware)

Do not move to hardware until all 5 SITL scenarios pass 10/10 runs with `< 10 cm` touchdown error:

1. **Nominal Offset Landing**: Drone starts `15 m` horizontally away at `15 m` altitude $\to$ homes on `1668` $\to$ locks 6DOF at `~5 m` $\to$ lands within `5 cm` of pad center.
2. **Arbitrary Initial Yaw (`0°`, `90°`, `180°`, `270°`)**: Confirms zero sign flips in $R_{\text{FRD} \leftarrow S}$ and yaw alignment.
3. **Turbulent Wind Injection**: Enable Gazebo wind plugin (`5–8 m/s` gusts) to verify the descent-cone gate holds altitude during gusts instead of slamming beside the pad.
4. **Forced Optical Occlusion**: Temporarily kill `fake_kipa_node` for `1.0 s` at `2 m` altitude $\to$ verify drone brakes, climbs smoothly to `3.5 m`, and re-acquires lock; kill for `4.0 s` $\to$ verify clean fallback to PX4 `AUTO.LOITER` / QGC RTL.
5. **Geofence Boundary Test**: Verify QGroundControl `gecgoatest1.plan` geofence action halts the drone safely if a bad setpoint is injected.

---

## Part 4: Hardware Setup & Execution on Raspberry Pi 5 Onboard the Drone

### 4.1 Hardware Architecture & Wiring on the Drone

```mermaid
flowchart TD
    LIPO["Drone Flight LiPo (4S / 6S)"] --> PDB["Power Distribution Module"]
    PDB -->|Power Port| PIX["Pixhawk Flight Controller (PX4)"]
    PDB -->|Dedicated 5V 5A UBEC| PI5["Raspberry Pi 5 (Ubuntu 24.04 ARM64 + ROS 2 Jazzy)"]
    PI5 -->|USB-A 5V 250mA Power| KIPA["Sixdof Kipa Sensor (Belly Mounted, Facing Down)"]
    KIPA <-->|RJ45 Gigabit Ethernet Static IP| PI5
    PIX <-->|TELEM2 UART TX/RX/GND @ 921600 baud| PI5
    PIX <-->|TELEM1 SiK Radio| QGC["Laptop Running QGroundControl"]
    RC["RC Transmitter (Pilot Safety Override + Kill Switch)"] -->|SBUS / CRSF| PIX
```

#### Critical Hardware Rules for Raspberry Pi 5 + Pixhawk + Kipa:

1. **Power Supply (DO NOT power Pi 5 from Pixhawk `TELEM2`!)**:
   - Raspberry Pi 5 draws up to **5V @ 5A (25W)** under CPU spikes (plus `250 mA` for the Kipa USB power lead), whereas Pixhawk `TELEM` rails are rated at `1.5A` max.
   - Power the Pi 5 via a dedicated **5.1V / 5A buck regulator (UBEC)** wired directly from the drone's PDB, feeding the Pi 5 USB-C power port (or 5V + GND GPIO header pins 2/4 and 6 with `usb_max_current_enable=1` in `/boot/firmware/config.txt`).
   - Connect ONLY **3 wires** between Pixhawk `TELEM2` and Pi 5 GPIO UART0:
     - `TELEM2 TX` $\to$ `Pi 5 Pin 10 (GPIO15 / RXD0)`
     - `TELEM2 RX` $\to$ `Pi 5 Pin 8 (GPIO14 / TXD0)`
     - `TELEM2 GND` $\to$ `Pi 5 Pin 6 (GND)` *(Leave `TELEM2 +5V` disconnected!)*
2. **Pi 5 UART Configuration (Raspberry Pi 5 Specific!)**:
   - On Raspberry Pi 5 (RP1 southbridge), UART0 on GPIO 14/15 maps to **`/dev/ttyAMA0`** once enabled. Edit `/boot/firmware/config.txt`:
     ```ini
     dtparam=uart0=on
     dtparam=uart0_console=off
     ```
   - Disable any serial login shell: `sudo systemctl disable --now serial-getty@ttyAMA0.service` and remove `console=serial0,115200` from `/boot/firmware/cmdline.txt`.
3. **PX4 Parameters for Native ROS 2 (`uXRCE-DDS`) over `TELEM2`**:
   - Unlike the older MAVSDK guide (which ran MAVLink over `TELEM2`), configure Pixhawk in QGroundControl to run PX4's native `uxrce_dds_client` on `TELEM2`:
     - `MAV_1_CONFIG = 0` *(Disable MAVLink on TELEM2 so it doesn't collide with DDS; keep `MAV_0_CONFIG = TELEM 1` for your QGC telemetry radio!)*
     - `UXRCE_DDS_CFG = 102` (`TELEM 2`)
     - `SER_TEL2_BAUD = 921600`
     - `COM_RCL_EXCEPT = 4` *(only if using joystick via QGC; for outdoor flight, ALWAYS bind a physical RC transmitter switch to `Position` / `Return` mode and a dedicated `Kill` switch!)*
4. **Kipa Ethernet Setup on Pi 5 (`netplan` Static IPv4, IPv6 Disabled)**:
   - Install `net-tools` (`sudo apt install net-tools` — **required** by `libSdsFalcon.so` on Linux to manage `ifconfig`/`arp`!).
   - Configure `/etc/netplan/60-kipa-eth.yaml` on `eth0`:
     ```yaml
     network:
       version: 2
       ethernets:
         eth0:
           dhcp4: false
           dhcp6: false
           accept-ra: false
           link-local: []
           addresses:
             - 192.168.10.1/24
     ```
   - Apply with `sudo netplan apply`. Turn Wi-Fi off during critical flight tests (or keep `wlan0` purely on a `5 GHz` debug hotspot with Wi-Fi power-save disabled: `sudo iw dev wlan0 set power_save off`).
5. **Mechanical Mounting of Kipa**:
   - Mount Kipa rigidly on vibration-damping standoffs looking straight down through a clear opening unobstructed by landing legs (`120°` cone!).
   - Measure `(dx, dy, dz)` from Pixhawk/drone CG to Kipa optical center and update `kipa_link` static transform.

---

### 4.2 Software Deployment on Raspberry Pi 5

1. **OS**: Flash **Ubuntu Server 24.04 LTS (64-bit ARM64)** onto a high-endurance microSD or NVMe HAT on the Pi 5.
2. **Install Native ROS 2 Jazzy & `MicroXRCEAgent`** directly on the Pi 5 (no Distrobox needed because Ubuntu 24.04 is Jazzy's native OS!).
3. **Clone Repo & Build Workspace**:
   ```bash
   cd ~/autonomousdrone_project/ros2_ws
   colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```

   *(Because `CMakeLists.txt` detects `aarch64`, `falcon_pkg` automatically links `bin/rpi64/libSdsFalcon.so`!)*
4. **Create Flight Launch File (`hardware_flight.launch.py`)**:
   - Launches:
     1. `MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600`
     2. `falcon_pkg` (`falcon_manager_node`) with your 6-beacon map (`1664..1678`), `sensor_id`, `sensor_network_name: "eth0"`, `auto_start: true`, and **`playback_mode: RECORD`** writing timestamped logs (`/home/ubuntu/flight_logs/flight_YYYYMMDD_HHMMSS.bin`)!
     3. `precision_landing` (**exact same binary/code tested in Gazebo SITL!**), alongside `ros2 bag record` logging `/falcon/*` and `/fmu/*` topics.
5. **`systemd` Autostart Service (Optional once bench-tested)**:
   - Configure a `systemd` unit (`drone-autonomy.service`) to launch `MicroXRCEAgent` and `falcon_pkg` on boot, while keeping `precision_landing` armed/gated until triggered by QGC or an RC auxiliary channel.

---

### 4.3 Progressive Field-Testing Checklist (Do Not Skip Steps!)

- [ ] **Step 1 — Bench Test (Props OFF)**: Power drone + pad. SSH into Pi 5. Verify `/fmu/out/vehicle_status_v1` and `/falcon/sixdof` (`~400 Hz`, `valid=true`) both stream simultaneously in `ros2 topic hz`.
- [ ] **Step 2 — Handheld Walk / Frame-Sign Verification (Props OFF)**: Hold the drone `1.5 m` above the pad. Move the drone **1 m North** $\to$ verify `precision_landing` commands a **South (`-v_N`)** velocity correction. Move **1 m East** $\to$ verify **West (`-v_E`)** velocity correction. Rotate **+30° clockwise** $\to$ verify counter-clockwise yaw-rate command. *(90% of first-flight crashes come from a rotated sensor matrix—this 2-minute props-off test catches 100% of them!)*
- [ ] **Step 3 — Manual Flight + Passive `.bin` Recording (Props ON)**: Fly manually in PX4 `Position` mode over the pad at GEC Goa (`15 m` down to `0.5 m` in daylight) with Offboard **disabled**, while `falcon_pkg` records a `.bin` file and `rosbag2` logs `/falcon/*` + `/fmu/out/*`. Replay that flight `.bin` on your laptop to verify outdoor sunlight range (`Basalt-D` vs `1668` beacon) before letting the controller touch the sticks.
- [ ] **Step 4 — High-Altitude Offboard Engagement (`5–8 m` Hover)**: Hover manually over the pad at `6 m`. Flip into Offboard mode while keeping a finger on the RC `Position` override switch. Verify stable `COARSE_HOMING_ANGLE` and `PRECISION_ALIGN_6DOF` station-keeping above the pad for `30 s`, then switch back to manual and land.
- [ ] **Step 5 — Full Autonomous Approach, Precision Descent & Touchdown**: Upload `gecgoatest1.plan` in QGroundControl, arm, take off to `12–15 m`, trigger autonomous precision landing, and monitor live telemetry through `COARSE_HOMING_ANGLE` $\to$ `PRECISION_ALIGN_6DOF` $\to$ `FINAL_DESCENT_6DOF` $\to$ `BLIND_FLARE_LAND` $\to$ automatic disarm on the pad.
