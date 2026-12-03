# Fact-check of `process.md` and `REVIEW.md`

**Date:** 2026-12-03
**Scope:** Every checkable claim in `process.md` (the 2026-11-25 "End-to-End Guide") and `REVIEW.md` was checked against the repo itself: the SDK headers and binaries, vendor PDFs, datasheets, `Raw/falcon_log.bin`, `Raw/raw_csv/*.csv` and `gecgoatest1.plan`. They were also checked against the local PX4 source (`~/Code/PX4-Autopilot`, tag **v1.17.0**) and `~/Code/ws_px4` (`px4_msgs` `release/1.17`).
**Bottom line:**
- `REVIEW.md` is accurate. It is a static code review and it holds up.
- `process.md` gets the overall direction right: SDK v2.0.1, ROS 2 over uXRCE-DDS, sim first, then the Pi.
- But `process.md` has several wrong facts, and one design-breaking assumption: the 6DOF `valid` flag, below. It should be **superseded, not patched**.
- This report keeps `process.md` unchanged so the comparison stays possible.

---

## 1. How this was checked

| Area | Method |
|---|---|
| Sensor log | `Raw/falcon_log.bin` was **replayed through the shipped SDK v2.0.1 library** (`bin/ubuntu/libSdsFalcon.so`) with an *empty* `Config` and `DataPlaybackMode::PLAYBACK`. The replay reproduced every vendor CSV in `Raw/raw_csv/` to print precision: 35,606 pose rows, 186,503 relative-angle rows and 38,270 FOV-report rows. The `.bin` was also parsed byte-by-byte. |
| Beacon 1668 position | Rays from the sensor to beacon 1668 were intersected by least squares. Two independent methods were used: a per-frame pose solved from the six mapped beacons, and the SDK's own `Pose6Dof`. The method was first validated by leaving out each mapped beacon in turn and re-triangulating it. Errors were 0.6–17.6 mm. |
| SDK / ROS 2 / MAVSDK code | The code was read line by line against each claim. |
| Vendor docs | The User Guide, API PDF, ROS 2 Package Guide, PX4 setup PDF, DroneSdk/MAVSDK guide, Crochet guide, all 7 datasheets and the beacon screenshots in `Photos/` were read. |
| PX4 | The local v1.17.0 source was read: commander offboard checks, failsafe, params YAML, `uxrce_dds_client`, EKF2, navigator precland, and Gazebo models and worlds. |

The log analysis can be re-run with [`tools/falcon_log_analysis/run_all.sh`](../../tools/falcon_log_analysis/README.md). It also works on any new `.bin` recording.

---

## 2. Findings that change the design (read these first)

### C1. `Pose6Dof.valid` never goes false, even when tracking fails

- In the whole recording, `valid == 1` on **100 % of rows**.
- **Before the one real relocalization:** the reported σ grew to **89 cm** and the position **froze for 97 rows**, all still `valid = 1`. Then came a 3.03 s gap with no pose output. On relock the pose **jumped 0.355 m**.
- **Two more failures the SDK never flagged:**
  - Rows 22807–22958: σ reached 66 cm, then a 13 cm jump.
  - Rows 32038–32078: σ reached 15 cm, then a 13.5 cm jump.

**Consequences:**
- Every transition in `process.md`'s landing state machine keys on `Pose6Dof.valid`, so as designed it would never detect a loss.
- The controller must gate on all three of these:
  - **time since last pose** (stale data), because output simply stops during relocalization;
  - **variance thresholds** (`var_x/y/z`, `var_h/p/r`);
  - **jump/innovation checks** (a large step between consecutive poses).
- The simulated sensor must reproduce *this* failure signature: stop publishing, inflate variance, freeze, jump on relock. `process.md` has it publish `valid=false` instead. A controller tuned against `valid=false` is tuned against a signal the real sensor does not send.

### C2. Beacon ranges are wrong, and the long-range homing plan exceeds them

From the vendor Beacon Summary Chart (`Datasheets/dcad42_10c6fe…pdf`) and `Photos/Screenshot 2026-10-10 2321*.png`:

| Beacon (driver) | Electrical power | Range | Emission half-angle |
|---|---|---|---|
| Low Power LED (Basalt-D) | 0.7 W | 0.15–8.0 m indoor. Outdoor read off plots: ≈6.5 / 5.7 / 4.7 m at sensor angle 0° / 30° / 45° | ±80° |
| Low Power LED (Basalt-L) | 0.3 W | 0.05–3.2 m | ±80° |
| Low Power LED (Shale 2A) | 0.5 W | 0.11–7.6 m | ±80° |
| **High Power "100W" LED** (Shale) | 1.5 / 3.5 / 5.5 W at 2 / 4 / 6 A | 16.3 / 21.1 / 26.3 m indoor, about **13 m outdoor at 2 A** | ±65° |
| High Power LED **with cone** | — | min 1.5–2.2 m, up to **40.5 m** | ±35° |
| VCSEL | 15 W | 2.7–100 m, **not eye-safe** | ±10° |
| HYFS16 | 144 W, AC mains | 6–100 m | ±45° |

- **Correction:** `process.md` treats "1.5 W Shale 2A (0.40–16.3 m)" and "100 W LED (40–100 m, ±65°)" as two beacons. They are **the same High Power LED**: "100W" is the LED's rating, and 1.5 W is the electrical draw at 2 A. Nothing at ±65° reaches 40–100 m.
- **Consequence:** `process.md`'s Phase 4 scenario ("start 15 m horizontally away at 15 m altitude → home on 1668") is a **21 m slant range**, beyond the bare High Power LED outdoors at 2 A. The homing envelope depends on **how 1668 is actually driven** (current, cone or no cone). That is a hardware fact to confirm. See §7.

### C3. The noise figures describe ~2 m range, not 1 m, and they are accuracy, not jitter

- The quoted σ values (median position (1.5, 2.2, 2.8) cm; attitude (0.39, 0.39, 0.32)°) **reproduce exactly** from `pose_6dof.csv`. But:
  - The recording spans sensor-to-map distances of **0.67–2.81 m (median 1.99 m)**, not "~1 m". Below 1.2 m the reported σ is ≈0.7 cm. At 1.8–2.4 m it is (1.7, 2.5, 3.1) cm.
  - Real **sample-to-sample jitter is ~0.35–0.65 mm** (std of second differences), 20–40× smaller than the reported σ.
  - An independent per-frame solution agrees with `Pose6Dof` to a median of (−4, −2, +1) mm, with spread (13, 17, 7) mm and a 95th percentile of 45 mm. So the reported σ is realistic as an **accuracy (slowly varying bias)** figure.
  - The attitude σ looks up to ~2× optimistic: there is a 0.78° constant offset plus 0.76° median scatter against the independent solution.
  - The variances are quantized in steps of 2⁻¹⁶. The attitude "medians" are just two adjacent steps.
- **Consequence:** the simulator noise model in `process.md` uses those σ values as a 1 m baseline and scales by d², which overstates noise ~4× at 2 m. Model it as a **slow bias (cm level) plus small white jitter (sub-mm to mm)**, scaling with distance from the measured points.
- **Rate:** the sensor produced **380.0 Hz** frames (38,279 frames, none dropped), and 99.5 % of frames carried a pose while locked (≈378 Hz). "~348 Hz" is just the row count divided by the full duration, including 3.5 s before first lock and the 3 s gap. 400 Hz is the datasheet figure. The User Guide even says "up to 1000".

### C4. The PX4 offboard and failsafe facts are partly wrong

Checked in v1.17.0 source:

- **"Setpoints must stream at ≥ 20 Hz" is wrong.**
  - The only gate is that the latest `OffboardControlMode` is younger than `COM_OF_LOSS_T` (default **1.0 s**) (`commander/HealthAndArmingChecks/checks/offboardCheck.cpp:46-47`).
  - The docs call this "≥ 2 Hz proof of life".
  - `trajectory_setpoint` freshness is not checked there.
  - The official example streams at 10 Hz. Streaming at 20–50 Hz is fine, but it is not a requirement.
- **Offboard loss action:** `COM_OBL_RC_ACT` default is **0 = Position mode**, which assumes a pilot on the sticks. For flights where RC may be absent, set it to **4 (Land)** or **5 (Hold)**. `process.md` never mentions it.
- **`COM_RCL_EXCEPT = 4`:** bit 2 means *"ignore RC loss while in Offboard"*. `process.md`'s explanation ("only if using joystick via QGC") is muddled. If the controller is later built as a ROS 2 *external mode*, the bit is **3 (value 8)**, not 4.
- **`MAV_1_CONFIG = 0`** is already the generic default; MAVLink is on TELEM1 only. Setting it is harmless and only needed if your board/airframe overrides it. Never run MAVLink and uXRCE-DDS on the same port.
- **`EKF2_GPS_CTRL = 7`** is the default (lat/lon + alt + 3D vel), so setting it does nothing.
- **`EKF2_EV_CTRL = 11`** = horizontal pos + vertical pos + yaw. That is correct.
- **`EKF2_HGT_REF`:** 0 baro, 1 GPS (default), 2 range, 3 vision. Changing it requires a reboot.
- **QoS:** confirmed. PX4 publishes `/fmu/out/*` as BEST_EFFORT + TRANSIENT_LOCAL, so a RELIABLE subscriber receives nothing. Publishing to `/fmu/in/*` with default QoS works.
- **Topic names (v1.17):**
  - `_v1` suffix: `vehicle_status_v1`, `vehicle_local_position_v1`, `vehicle_attitude_setpoint_v1`, `home_position_v1`, `battery_status_v1`, `arming_check_*_v1`.
  - **No suffix:** `vehicle_land_detected`, `vehicle_attitude`, `vehicle_odometry`, `trajectory_setpoint`, `vehicle_command`.
  - **Trap:** `px4_ros_com/src/examples/offboard_py/offboard_control.py` subscribes to the *unsuffixed* `vehicle_local_position` / `vehicle_status`, so it **receives nothing** against v1.17.

### C5. The wind test cannot run as written

- `Tools/simulation/gz/worlds/windy.sdf` declares `<wind>5 2 0</wind>` but loads **no WindEffects system**.
- No x500 model sets `<enable_wind>`.
- As shipped, nothing pushes the drone. To test gusts, either add the WindEffects system to the world and `enable_wind` on the x500 base link, or apply disturbance forces via the already-loaded `ApplyLinkWrench` system. Both are untested here.

### C6. The SDK needs root-level networking at runtime

`strings` on `libSdsFalcon.so` and the SDK header (`SdsFalcon.h:69,79,85,90,169,254`) show the following:

- The library shells out to `arp`, `ifconfig` and `ip`, and **runs `sudo -n arp -s <ip> <mac> -i <iface>`** to add the sensor to the ARP table. It also runs `sudo chmod 666 <file>` on a file it creates.
- It needs `net-tools` installed.
- A `systemd` service on the Pi must therefore run as root, or the service user needs a **passwordless sudoers rule for `/usr/sbin/arp`**. `process.md`'s autostart section misses this, and the service would fail silently on `sudo -n`.
- Set **either** `sensor_network_name` (e.g. `eth0`) **or** `sensor_ip`, never both. Setting both raises event `ConfigHasBothNetworkAndIp`.
- `process.md`'s netplan block is **consistent with the vendor guide**: manual IPv4 /24, IPv6 disabled, Wi-Fi off recommended.

### C7. 6DOF is lost just before touchdown, and the mount height decides by how much

The FOV is a **cone**, not a square.
- In the log the largest radial angle is 67.4°, and the largest single-axis angle is 67.2°.
- Beacons seen in the image corners never exceeded 66° radial.
- This is consistent with the header's "±60° vision cone around the y-axis".

With the sensor centred over the measured pad:

| Sensor height above pad | Visible mapped beacons (60° cone) | 6DOF |
|---|---|---|
| > 0.245 m | all 6 | yes |
| 0.173–0.245 m | only the 2 edge beacons (0.30 m radius); the corners at 0.424 m radius are out | **no** (needs ≥ 3) |
| < 0.173 m | none | no |

- At the observed edge limit of ≈65°, those thresholds shrink to 0.198 m and 0.140 m.
- When the drone is **on the ground**, the sensor sits at its mount height above the pad (belly clearance). That number decides whether 6DOF survives to touchdown or a short blind final descent is needed. `process.md`'s `BLIND_FLARE_LAND` at ≤ 0.30 m is the right idea.
- `process.md`'s explanation contradicts its own numbers: it says corners leave below 0.25 m but computes 0.25·tan 60° = 0.433 m > 0.424 m. The cone thresholds above are the correct ones.

---

## 3. `REVIEW.md` — claim by claim

| Claim | Verdict | Notes |
|---|---|---|
| Line-ending noise: tracked files show modified but `git diff --ignore-cr-at-eol` is empty | **Confirmed** | 83 files. No `.gitignore` / `.gitattributes`. |
| Large binaries in git, no LFS; `Raw/` untracked | **Confirmed** | `Raw/` is 54 MB (`falcon_log.bin` 30 MB + CSVs + zip). |
| Duplicated nested folders from zip extraction; one-line README | **Confirmed** | |
| `falcon_pkg` bundles v1.7.0 header; SDK dir is v2.0.1 | **Confirmed** | `README.txt:69`; v2 `SdsFalcon.h:135`; pkg header changelog tops out at `1.7.0 \| 24/11/2024` (`:167`). |
| `falcon_pkg` CMake: `lib/` missing, `ENV{LD_LIBRARY_PATH}` at configure time, `.so` not installed, `GNUXX`/`CXXX` typos | **Confirmed** | `CMakeLists.txt:4,60,63,65,78-89`. The build hits `FATAL_ERROR` until the `.so` is supplied. |
| `falconManager_` declared before publishers → use-after-free window at shutdown | **Confirmed** | `falcon_manager_node.hpp:42` vs `:62-69`; no destructor. The race window is narrow and only at shutdown. |
| `handleInitialize6Dof` duplicates map/calibration on repeat calls | **Confirmed** | `falcon_manager_node.cpp:228,240`. No `clear()`. |
| No mutexes; `uint8_t >= 0`; no `rclcpp::ok()` guards | **Confirmed**, mutex point mostly moot | Config members are only touched by service handlers on the single-threaded executor. The real cross-thread hazard is publishing from SDK threads. |
| SDK examples/python CMake hardcode `windows_gcc`; `pybind11` subdir missing | **Confirmed** | `examples/CMakeLists.txt:27`, `python_bindings/CMakeLists.txt:8,35`. |
| MAVSDK example bugs: `(0,4)` out-of-bounds, missing `break`s, inverted timer, unconditional state jumps, unchecked `.value()`, busy-spin `continue`s | **All confirmed** | `RelLightHover.cpp:74,119,171-173`; `DroneControl.cpp:73,115,149,159,185,187`; `DroneSixdofHover.cpp:103,115,148,157,181,195`. |
| Option: "obtain the matching v1.7.0 `.so`" | **Not recommended** | v2.0.1 is what ships for every platform and what recorded `falcon_log.bin`. |

---

## 4. `process.md` — claim by claim

### Part 0 — SDK and version mismatch

| Claim | Verdict | Notes |
|---|---|---|
| v2.0.1 removed RelativeBeacon / TrackingMode / NetworkAdvancedConfig / config-level ShutterSettings | **Confirmed** | v2 header changelog `:136`. `TrackingMode` became read-only `TrackingState` in the heartbeat. |
| v2 streams `Pose6Dof` and `RelativeAngle` simultaneously after one `initialize()` + `start()` | **Confirmed** | Header `:107-109`, `:136`. No mode switch exists. 6DOF needs `Config::map`; relative angles do not. |
| `.bin` playback: `DataPlaybackMode {NONE=1, RECORD=2, PLAYBACK=3}` + path | **Confirmed** | Header `:472-489`. |
| `falcon_log.bin` is v2.x format | **Confirmed** | Replayed with v2.0.1 and ended with a v2-only `PlaybackReachedEndOfFile` status. |
| `rpi64/libSdsFalcon.so` depends only on standard libs | **Confirmed, incomplete** | `NEEDED` = libc/libstdc++/libm/libpthread/libdl/libgcc_s; glibc ≥ 2.29 (x86: ≥ 2.27). There are also *runtime* dependencies on `net-tools`, `ip`, and `sudo arp` (C6). |
| ROS messages need `std_msgs/Header` timestamps | **Confirmed and stronger** | The **SDK structs have no timestamp at all** (`Pose6Dof`: `valid, x,y,z, qw,qx,qy,qz, var_x..var_r`). The wrapper is not dropping one; you must stamp on receipt. |
| v2 struct fields (`NetworkConfig`, `Config`, `Heartbeat`) | **Confirmed** | `NetworkConfig{sensor_id, sensor_network_name, sensor_ip, udp_read_port}`; `Config{networkConfig, map, gyroCalibration, skip_gyro_calibration=true, no_gyro_mode=false}`; `Beacon{x,y,z,id}`. |
| `falcon_pkg` fixes (CMake arch detect, RPATH + install, member order, clear vectors, `rclcpp::ok()`, auto-start params) | **Correct as far as they go** | See §5 for what's missing. |

### Part 1 — empirical parameters

| Claim | Verdict | Notes |
|---|---|---|
| 6-beacon map at `.bin` offsets 9840–10160, IDs 1664/1665/1671/1672/1677/1678 at (±0.3, 0, {+0.3, 0, −0.3}) | **Confirmed exactly** | Six records with tag `756`, 64 bytes apart. Coordinates are **fixed-point, 1/65536 m** (±19660 → ±0.29999 m). No other map in the file. |
| 1668 seen 25,848×, width up to 10.92 px vs < 1.35 for others; "Unknown coded beacon observed ( 6 8 4)" | **Confirmed** | Max width 10.925 vs 1.3485. The message appears 370×, all inside the relocalization window. |
| **1668 sits at (0, 0, +0.30) — top-centre between 1665 and 1664** | **Confirmed to ~2 cm** | Triangulated (0.002, −0.017, 0.292) by method A and (0.004, −0.021, 0.285) by method B. Sensor positions spanned 1.0 × 0.8 × 2.6 m and view directions spanned ~65°, so the geometry is well-conditioned. |
| 1668 is a "100W" LED | **Unverifiable from data, plausible** | Intensity saturates near 150 for every beacon. Only its wide peak stands out (median 6.6 px under 1.2 m), which fits a big emitter. Confirm on the hardware. |
| "Per User Guide §4.1: don't put a high-power beacon in the map" | **Confirmed** | User Guide v6 §4.1 step 5 (p.10) and A.8 (p.19). |
| Rate 400 Hz / ~348 Hz | **Partly** | See C3. Real frame rate is 380 Hz. |
| Latency < 2 ms; FOV 120°×120° (±60°); accuracy < 0.5° | **Confirmed** | Kipa datasheet p.1–2. The FOV behaves as a cone (C7). |
| Small LED 0.15–8 m indoor / ~5.5 m outdoor | **Partly** | Indoor confirmed. No outdoor number in the docs; plots read 4.7–6.5 m depending on angle. |
| "1.5 W Shale 2A 0.4–16.3 m" and "100 W LED 40–100 m ±65°" | **Wrong** | Same beacon (C2). |
| ≥ 3 non-collinear mapped beacons for 6DOF; `DevFeatures.h localization_features = 3` | **Confirmed** | `DevFeatures.h:31`, default 3, tunable 3–10. API PDF §1.5. |
| Empirical noise "at ~1 m" | **Numbers right, distance wrong** | See C3. |
| Home 15.42734419 N, 73.9815321 E, 121 m | **Confirmed** | `gecgoatest1.plan` holds only home + one 13-vertex inclusion geofence. No mission items, no rally points. |
| Sensor frame: +x right, +y out of the optical window, +z completes right-handed | **Confirmed** | Header `:100`. |
| `Pose6Dof` = sensor pose in map frame (T_M←S) | **Confirmed** | Header `:282`. Also confirmed from data: reading it the other way gives 0.58 m errors. |
| Vendor mounting matrix R_FRD←S = [[0,0,1],[1,0,0],[0,1,0]] | **Confirmed** | `DroneSixdofHover.cpp:255-259` (same in all three examples). |
| "…then +z_s points along **−X_FRD (rear)** — OR if rotated 90° as in DroneSixdofHover…" | **Wrong** | With x_s → right and y_s → down, right-handedness gives z_s = Y × Z = **+X (forward)**. That *is* the vendor matrix; there is no "rotated 90°" alternative. |
| −y_map points up above the pad | **Confirmed** | Sensor above the pad has y < 0 throughout the log (−1.50 to −0.67 m). |

### Part 3 — simulation and PX4

| Claim | Verdict | Notes |
|---|---|---|
| Phase 1: replay `.bin` through an upgraded `falcon_pkg` | **Works, but there is a cheaper path** | The SDK replays the `.bin` with an **empty Config, no sensor and no ROS**. Transform and estimator work can start immediately, in parallel with the `falcon_pkg` port. |
| Relative-angle model `x_angle = atan2(x, y)`, `z_angle = atan2(z, y)` | **Confirmed** | Ray ∝ (tan x_angle, 1, tan z_angle) fits the data with a 0.7 mrad median residual; other definitions fit at 7–8 mrad. |
| FOV gate as two independent ±60° axis checks | **Wrong shape** | Use a radial (cone) check (C7). |
| Noise: σ = (1.5, 2.2, 2.8) cm × max(1, d²) | **Wrong baseline/model** | See C3. |
| `σ_θ ≈ 0.003 rad`; intensity `I₀≈110`, `W₀≈0.06/5.0` | **Uncalibrated** | Angle residuals are ~0.7 mrad. Intensity saturates near 150 and moves with auto-shutter (shutter cycled 4–16 in the log). Don't base logic on intensity. |
| `sensor_count` 3/2/1 assigned by off-axis angle bands | **Invented** | `fov_report` shows 3/2/1 optical sensors in 76/13/11 % of rows; no angle rule is documented. |
| Publish `valid=false` when < 3 beacons | **Unrealistic** | See C1. |
| Pad pose from `/world/<w>/dynamic_pose/info` | **Unverified, likely incomplete** | A static pad model is not a dynamic entity. Take its pose from the world SDF/a parameter, or use `/world/<w>/pose/info`. |
| Terminal 2 runs `make px4_sitl gz_x500` | **Inconsistent** | That loads the *default* world, not the custom pad world. Use `PX4_GZ_WORLD=<world> make px4_sitl gz_x500` (or a generated `gz_<model>_<world>` target). |
| GPS + offboard **velocity** setpoints toward the pad as the primary mode | **Sound** | No PX4 change needed. The vendor examples use offboard **position** setpoints instead. Alternatives in §5. |
| Attitude-compensate the relative-angle bearing using roll/pitch | **Correct and important** | The vendor examples ignore roll/pitch and the lever arm entirely. |
| Offboard ≥ 20 Hz | **Wrong** | See C4. |
| QoS `SensorDataQoS` for `/fmu/out/*` | **Confirmed** | |
| Phase 4: 15 m out / 15 m up start; wind gusts; 10/10 runs < 10 cm | **Range and wind problems** | See C2 and C5. |

### Part 4 — hardware

| Claim | Verdict | Notes |
|---|---|---|
| Pi ↔ TELEM2 wiring (Pi pin 8 TXD → TELEM2 RX, pin 10 RXD ← TELEM2 TX, pin 6 GND), +5 V left disconnected; separate UBEC for the Pi | **Confirmed** | Matches the vendor PX4 setup PDF (which used a Pi 3B and a separate battery). |
| Kipa power 5 V / 250 mA from Pi USB | **Confirmed** | Datasheet p.2. The flyer says 200 mA. |
| "Gigabit Ethernet" | **Not in docs** | Docs say Ethernet (UDP), RJ45. |
| `UXRCE_DDS_CFG = 102` (TELEM2), `SER_TEL2_BAUD = 921600` | **Confirmed** | 921600 is already the TEL2 default. |
| `MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600` on the Pi | **Plausible** | Pi 5 maps GPIO14/15 UART0 to `/dev/ttyAMA0` with `dtparam=uart0=on`. The `uart0_console` param was not verified. |
| netplan static IPv4, IPv6 off, `net-tools` required | **Confirmed** | Plus the `sudo arp` requirement (C6). |
| `systemd` autostart of `falcon_pkg` | **Incomplete** | Needs root or a sudoers rule for `arp` (C6). |
| "Exact same binary" in SITL and on the Pi | **Nit** | Same *source*, rebuilt for aarch64. |
| Progressive field-test checklist (props-off sign test first, manual-flight recording, hover engage, full auto) | **Good** | Keep it. Add the C1 gating checks and a `COM_OBL_RC_ACT` check. |

---

## 5. Issues neither document mentions

### `falcon_pkg` (ROS 2 wrapper)

- **It never calls `start()`.** Tracking starts via the v1 `set_tracking_mode` service. That handler never fills its response and doesn't check that init succeeded.
- **`get_gyro_calibration` blocks the single-threaded executor** for its whole duration (default 30 s). The init handlers can also block for seconds.
- **`Heartbeat.msg` is v1-shaped** (`current_tracking_mode`, `current_tracking_mode_state`). v2 has only `current_tracking_state`.
- **`initialize_network` cannot set `sensor_ip`.** Only the separate "advanced" service does.
- **Publishers use default QoS depth 10** for a ~380 Hz stream. `SensorDataQoS` suits better.
- **The ROS 2 Package Guide spells the services `/intialize_*`**, but the code registers `initialize_*`.

### SDK v2.0.1

- **Replay works with an empty `Config`.** It was proven here. This contradicts a caution in the User Guide p.8 ("played on the currently given configuration").
- **Quaternion only, no Euler definition.** The doc string lists "(qx, qw, qy, qz)" and the `qz` comment says "x component"; both are typos. Struct order is w, x, y, z.
- **`README.txt` lists stale file names:** `playback.cpp`, `pyFalcon.cpp`.
- **`playback_replay.cpp` hardcodes a Windows path.**

### Vendor MAVSDK examples

- **They use the v1 API** and include `libs/falcon/...` and `libs/MAVSDK-1.4/...`, which aren't in the repo. They cannot build against v2 without a port.
- **They feed PX4 offboard position setpoints computed from a yaw-only drone attitude.** They ignore roll, pitch and the sensor lever arm, and send setpoints in an unthrottled busy loop.
- **They end with `action->kill()`** (a motor kill) 5 s after commanding land.
- **`quaternion_to_hpr` is non-standard.** `DroneControl.cpp:181` gates heading alignment on what is actually the roll term.

### PX4 v1.17 assets and limits

- **Sim models already exist:** `x500_mono_cam_down`, `arucotag`, `helipad`, `moving_platform`. Worlds include `aruco`, `windy` (see C5) and `moving_platform`. Model instance names are `<model>_<n>`, e.g. `x500_0`.
- **No PX4 `irlock`/landing-target simulation exists for gz.** Gazebo Classic needs Ubuntu 22.04, so it is not usable in the 24.04 container.
- **PX4's built-in precision landing** (`AUTO_PRECLAND`) exists, but it can only be fed via MAVLink `LANDING_TARGET`, because `landing_target_pose` is **not** in `dds_topics.yaml`. Adding it needs a PX4 rebuild. `vision_target_estimator` does not exist in v1.17.
- **Control can use the PX4 ROS 2 Interface Library** (`px4-ros2-interface-lib`) instead of raw offboard. It registers a custom flight mode with PX4's arming checks, failsafes and QGC visibility. It is experimental and not in the workspace, and a v1.17-compatible branch is unconfirmed.
  - A precision-landing example built on it exists in the Dronecode ROSCon-25 workshop repo (`precision_land`), using ArUco.

### Vendor's own PX4 integration (`sixdof_tracker_px4_setup_external.pdf`)

- **Hardware:** Holybro X500 V2, Pixhawk 6C, Raspberry Pi 3B (32-bit).
- **Link:** MAVLink on TELEM2 at 921600 (`MAV_1_CONFIG = TELEM 2`).
- **Control:** MAVSDK offboard position setpoints.
- **Not used:** vision fusion and PX4 precland. No EKF2 changes.

### Firmware and tools

- **The `.hex`** is Kipa firmware 0.4.95 / bootloader 0.1.16, an Efinix FPGA image.
- **Crochet** (Windows-only, run as admin) flashes firmware and toggles static/dynamic IP. Static IP needs firmware ≥ 0.4.95.
- **Compatibility** between SDK and firmware is reported at runtime only (`SensorFirmwareIsNotLatest` / `…NotCompatible`).

---

## 6. Measured reference data (from `Raw/falcon_log.bin`)

**Recording:**
- 2026-11-24 05:32:55 → 05:34:37 (102.27 s), 306,724 records.
- Record format: `"sDs"` + 3-char tag + `uint16` length, ending `FE FD FC FB 00 00 00 00`.
- `raw_csv.zip` is byte-identical to `raw_csv/`.

**Beacon map (map frame, metres; +y is the pad normal pointing into the pad, so the sensor above the pad has y < 0):**

| ID | x | y | z | Note |
|---|---|---|---|---|
| 1665 | −0.30 | 0 | +0.30 | mapped |
| 1678 | −0.30 | 0 | 0.00 | mapped |
| 1672 | −0.30 | 0 | −0.30 | mapped |
| 1664 | +0.30 | 0 | +0.30 | mapped |
| 1671 | +0.30 | 0 | 0.00 | mapped |
| 1677 | +0.30 | 0 | −0.30 | mapped |
| 1668 | ≈0.00 | ≈−0.01…−0.02 | ≈+0.29 | **unmapped**, triangulated (±~1–2 cm) |

**Per-beacon relative-angle stats:**

| ID | Count | Median intensity | Median width (px) | Max width (px) |
|---|---|---|---|---|
| 1664 | 21,817 | 6.8 | 0.069 | 0.33 |
| 1665 | 26,043 | 9.7 | 0.058 | 0.53 |
| **1668** | 25,848 | 19.9 | **1.81** | **10.92** |
| 1671 | 28,851 | 11.3 | 0.052 | 0.89 |
| 1672 | 27,854 | 17.1 | 0.040 | 1.35 |
| 1677 | 29,698 | 14.9 | 0.042 | 1.07 |
| 1678 | 26,392 | 14.1 | 0.043 | 0.98 |

**Pose coverage:**
- Ranges: x −0.75…0.29 m, y −1.50…−0.67 m, z −2.52…0.25 m.
- Distance to map origin 0.67–2.81 m (median 1.99 m).
- Sensor tilt from the pad normal 0.5°–121° (median 20.5°).
- First lock after 3.54 s.

**Timeline and other logs:**
- One logged relocalization (3.03 s gap).
- Two unflagged degradations (C1).
- Heartbeat: 118 rows, always comm OK.
- Shutter: auto, cycling 4–16.
- `dynamic_messages.csv` is empty.
- "Glee Bad Data" appears 7× in status messages.

**Conventions confirmed from data:**
- `Pose6Dof` is T_map←sensor.
- The relative-angle ray in the sensor frame ∝ (tan x_angle, 1, tan z_angle).
- FOV is a cone of ~60° nominal half-angle, with detections up to ~67° at the edge.

---

## 7. Open hardware facts to confirm before the plan is finalised

1. **How beacon 1668 is driven:** current (2/4/6 A) and whether it has a cone lens. This sets the homing range: ~13 m outdoors at 2 A bare vs up to ~40 m with a cone.
2. **Kipa mount height above the skids** when landed. This sets whether 6DOF survives to touchdown (C7).
3. **Flight controller model** and whether its airframe overrides `MAV_1_CONFIG`.
4. **Companion computer:** `process.md` assumes a Raspberry Pi 5 (aarch64 `.so` exists). The vendor's own setup used a Pi 3B.
5. **Outdoor light:** the only log is indoor or short-range (≤ 2.8 m). Outdoor range numbers are still read off vendor plots, not measured.
