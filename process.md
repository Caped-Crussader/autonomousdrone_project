Updated: 3/12/2026


# Autonomous Precision Landing — Design & Process

**Status:** draft for team review · **Date:** 2026-12-03
**Supersedes:** [`docs/archive/2026-11-25-process-superseded.md`](docs/archive/2026-11-25-process-superseded.md). The reasons it was replaced are in [`docs/reviews/2026-12-03-fact-check-process-and-review.md`](docs/reviews/2026-12-03-fact-check-process-and-review.md), which is called "the fact-check" below.
**Next step after approval:** a week-by-week implementation plan with tasks per team member.

---

## 1. What we are building and why

A quadcopter (X500-class, Pixhawk 6X, Raspberry Pi 5 companion computer) lands itself on a landing pad marked with Sixdof IR beacons and seen by a downward-facing Sixdof **Kipa** sensor. The system covers sensor → estimator → landing controller → PX4. It is developed in Gazebo first and then flown outdoors at the GEC Goa test site.

| Milestone | When (approx.) | Outcome |
|---|---|---|
| **M-Demo** | early Feb 2027 (~2 months) | Reliable autonomous landing on a **static** pad, outdoors |
| **M-Final** (project submission) | early Apr 2027 (~4 months) | Reliable autonomous landing on a **moving** pad (motorized platform or on top of a vehicle). The speed is whatever progress allows. |

### Goals
- **Repeatable touchdowns.** Touch down on the pad repeatedly, with the pad centre within **10 cm** (static) and the drone always fully on the pad (moving).
- **One controller codebase** for SITL and hardware. Only the sensor source (fake vs real) and the PX4 link (UDP vs serial) differ.
- **Safe failure.** Any loss of tracking ends in a controlled hold or climb, never a blind descent from height.
- **Evidence over assumptions.** Every sensor number used in sim or tuning is measured from our own logs, starting with the outdoor log in §9.

### Non-goals
- GPS-denied/indoor autonomous flight (feeding the sensor to PX4's EKF as external vision). It is not needed outdoors.
- Using PX4's built-in precision landing mode (approach C, §3).
- Changing the pad. It has **7 beacons, fixed**: 6 mapped small LEDs plus the 1668 homing LED. Nothing can be added near the centre.
- Camera/ArUco-based landing.

### Anti-goals (a failure even if it "works")
- Any touchdown partly off the pad, or onto the vehicle around a moving pad.
- A controller that trusts the sensor's `valid` flag. The real sensor never sets it false (fact-check C1).
- A sim that is easier than reality: a perfect sensor, no dropouts, no relock jumps, no latency.
- Behaviour on node crash, RC loss or sensor loss that nobody has tested.

---

## 2. Constraints and facts (all verified, see the fact-check)

### Hardware
- **Pixhawk 6X** running PX4 **v1.17.0**.
- **Raspberry Pi 5 8 GB** with Ubuntu 24.04 + ROS 2 Jazzy.
- **Kipa** sensor:
  - Ethernet/UDP, 5 V / 250 mA, 120° (±60°) cone field of view.
  - Datasheet rate 400 Hz; the **measured frame rate is 380 Hz**.
  - Mounted belly-down; **sensor is 10 cm above the pad when landed**.

### Pad (map frame `M`, metres)
- Beacons lie in the x–z plane; **+y points into the pad** (a sensor above the pad has y < 0).
- Mapped: 1665 (−0.3,0,+0.3), 1678 (−0.3,0,0), 1672 (−0.3,0,−0.3), 1664 (+0.3,0,+0.3), 1671 (+0.3,0,0), 1677 (+0.3,0,−0.3).
- **1668** is the High Power LED, driven at **4 A with no cone**, at ≈(0, −0.01, 0.29). It is **not** in the map (vendor rule).

### Ranges

| Item | Range | Status |
|---|---|---|
| Small LEDs | 0.15–8 m indoors; **~4.7–6.5 m outdoors** | Vendor plots, unmeasured by us |
| 1668 at 4 A | 21 m indoors; **~17 m outdoors** | Estimate, unmeasured |
| 6DOF lock (needs ≥3 mapped beacons) | Lost below **~0.25 m** sensor height when centred | Corner beacons leave the 60° cone |
| | No mapped beacon visible below ~0.17 m | |

Consequence: at touchdown (0.10 m) the sensor sees nothing, so **the last ~15–20 cm is always blind**.

### Sensor behaviour
- `Pose6Dof` is the sensor pose in the map, as a quaternion (w, x, y, z). It has **no timestamp**; stamp it on receipt.
- On failure it **stops publishing, inflates variance, freezes, then jumps 13–35 cm on relock**, while keeping `valid = 1`.
- Reported σ is about 0.7 cm under 1.2 m and about 2.5 cm at 2 m. Jitter is about 0.5 mm.
- Relative-angle ray in the sensor frame ∝ (tan x_angle, 1, tan z_angle).

### SDK v2.0.1
- One `initialize()` + `start()` streams 6DOF and relative angles together.
- It needs `net-tools`, runs **`sudo -n arp -s`** at startup, and replays `.bin` logs with an empty `Config`.

### PX4 v1.17
- Offboard needs a fresh `OffboardControlMode` (< `COM_OF_LOSS_T`, default 1 s).
- `/fmu/out/*` is BEST_EFFORT.
- Topic names: `vehicle_status_v1`, `vehicle_local_position_v1`, `vehicle_land_detected`, `vehicle_attitude`.

### Team and environment
- A multi-member team, mostly new to ROS 2/Gazebo.
- Dev environment: Fedora host + `px4` distrobox (Ubuntu 24.04), PX4 at `~/Code/PX4-Autopilot`, and `px4_msgs` (`release/1.17`) in `~/Code/ws_px4`.

---

## 3. Approaches considered

How the landing controller commands PX4:

| | Approach | Trade-off | Decision |
|---|---|---|---|
| **A** | Plain ROS 2 **Offboard** node streaming velocity setpoints | Works on v1.17 today with no new libraries; full control; easy pad-velocity feed-forward. We own the safety logic, and QGC shows only "Offboard". | **Chosen for M-Demo** |
| **B** | **Custom PX4 mode** via the PX4 ROS 2 Interface Library (`px4-ros2-interface-lib`) | Named mode in QGC, PX4 arming checks/failsafes, PX4 takes over if the node dies, can replace Land. Experimental library; v1.17 compatibility unconfirmed; more to learn. | **Spike in month 1; adopt for M-Final if the spike passes** |
| C | PX4's built-in precision land fed with `landing_target_pose` | Needs a PX4 rebuild for the ROS 2 input; little control over descent; assumes a static target. | Rejected (conflicts with the moving pad) |
| D | Sensor as external-vision odometry into EKF2 | Feeds the estimator, not the controller; only useful GPS-denied. | Not used (outdoors, GPS available) |

**Consequence for the design:** all landing logic lives in a ROS-independent C++ library (`landing_core`). A and B are thin wrappers around it, so the A→B move touches only the wrapper.

**B spike pass criteria:**
- The library builds against our `px4_msgs` `release/1.17`.
- A trivial custom mode registers in SITL, appears in QGC, can be selected, and hands back to PX4 cleanly when the node is killed.

---

## 4. System architecture

```mermaid
flowchart LR
  subgraph SENS["Sensor source (one of)"]
    FK["kipa_sim/fake_kipa_node<br/>(Gazebo ground truth → realistic Kipa output)"]
    FD["falcon_driver/falcon_driver_node<br/>(SDK v2.0.1: live sensor, RECORD, or PLAYBACK of .bin)"]
  end
  SENS -->|/falcon/pose6dof<br/>/falcon/relative_angles<br/>/falcon/heartbeat /falcon/status| W
  subgraph CTRL["Landing"]
    W["landing_offboard (A) → landing_mode (B)<br/>ROS 2 wrapper"] --> CORE["landing_core (C++ lib)<br/>measurement gating · pad estimator · FSM · control law"]
  end
  W <-->|/fmu/in/* · /fmu/out/*| AG["MicroXRCEAgent<br/>UDP 8888 (SITL) / serial ttyAMA0 921600 (Pi)"]
  AG <--> PX4["PX4 v1.17<br/>SITL + Gazebo  |  Pixhawk 6X"]
```

### Packages
All packages live in `ros2_ws/src/` in this repo. `px4_msgs` stays in the existing `~/Code/ws_px4` overlay, pinned to `release/1.17`, and is sourced before building `ros2_ws`.

| Package | Lang | Contents |
|---|---|---|
| `falcon_interfaces` | msg | `Pose6Dof`, `RelativeAngle(Collection)`, `FieldOfViewReport`, `Heartbeat` (v2 fields), `StatusMessage`. Every streamed message gets a `std_msgs/Header`. Depends on nothing proprietary. |
| `falcon_driver` | C++ | **New** thin node on SDK v2.0.1. It does **not** port `falcon_pkg`, which is v1-shaped throughout (fact-check §5). Details below. |
| `kipa_sim` | C++ | `fake_kipa_node`, pad SDF models (static and on a moving platform), Gazebo worlds, `ros_gz_bridge` config. |
| `landing_core` | C++ (no ROS dependency except in tests) | Frame transforms, measurement gating, pad estimator, landing FSM, control law. Unit-tested. |
| `landing_offboard` | C++ | Approach-A wrapper: subscriptions, timers, `OffboardControlMode` / `TrajectorySetpoint` / `VehicleCommand` publishing. |
| `landing_mode` | C++ | Approach-B wrapper (M-Final, if the spike passes). |
| `landing_bringup` | launch/yaml | `sim.launch.py`, `hardware.launch.py`, `replay.launch.py`; params: beacon map, mount transform, thresholds, gains. |

### `falcon_driver` node (decided)

**Parameters:**
- `sensor_id`
- **either** `network_name` (e.g. `eth0`) **or** `sensor_ip`, never both
- `map` (default: the measured 6 beacons)
- `playback_mode` (`none` / `record` / `playback`) and `playback_path`
- `auto_start`

**Behaviour:**
- Calls `initialize()` once at startup, then `start()`. There are no blocking service calls.
- Each SDK callback stamps `header.stamp = now()` on entry and publishes with `SensorDataQoS`. Status and heartbeat use reliable QoS.
- A destructor stops the SDK before the publishers are destroyed.
- CMake picks `bin/ubuntu` or `bin/rpi64` by architecture, installs `libSdsFalcon.so` and sets RPATH.

**`playback` mode** replays any `.bin` into ROS topics on a laptop with no hardware. Use it for estimator tests and for reviewing flight logs.

**`record` mode** is on for every real flight, writing `flight_YYYYMMDD_HHMMSS.bin`.

---

## 5. Frames and transforms (decided)

| Frame | Definition |
|---|---|
| `M` pad map | Origin at the pad centre. Beacons in the x–z plane, **+y into the pad**. +z_M points toward 1664/1665/1668 (the pad "front"). |
| `S` sensor | +x right, +y boresight (out of the lens), +z = x × y |
| `B` body | PX4 FRD |
| `N` local | PX4 local NED (from `vehicle_local_position_v1`) |

**Mount.** The vendor-confirmed rotation is:

```
R_BS = [[0,0,1],[1,0,0],[0,1,0]]
```

That is: sensor x → body right, sensor y → body down, sensor z → body forward. The lever arm `t_BS` (sensor optical centre in body FRD, metres) is **measured on the airframe** and set as a parameter.

**Pad position relative to the drone, from one 6DOF sample** (with `R_MS`, `p_MS` taken from `Pose6Dof`):
1. `p_S = −R_MSᵀ · p_MS` — pad centre in the sensor frame.
2. `p_B = R_BS · p_S + t_BS` — pad centre in the body frame.
3. `r_N = R_NB(t) · p_B` — pad centre relative to the drone in NED.
   - `R_NB` comes from `/fmu/out/vehicle_attitude`, **interpolated to the sample's stamp**.
   - This step removes roll and pitch. The vendor examples skip it; we must not.

**Pad heading:** `ẑ_M` expressed in `N` = `R_NB · R_BS · R_MSᵀ · e_z`. Used for optional yaw alignment and moving-pad direction.

**From one 1668 bearing (homing):**
1. `d_S ∝ (tan x_angle, 1, tan z_angle)`.
2. `d_N = R_NB · R_BS · d_S`.
3. Pad ≈ `d_N · (h / d_N.z)`, where `h` is the height above the pad: PX4 local altitude minus pad altitude.
   - Static pad: pad altitude = the 6DOF-derived value once seen, else the home altitude.
   - Moving pad: a vehicle-roof-height parameter.

Height error scales horizontal error, which is acceptable until 6DOF takes over. The 0.29 m offset of 1668 from the pad centre is corrected once the pad heading is known, or ignored before that.

**Unit tests must include** the props-off sign checks from §12 step 2:
- Move north → the pad appears south in `N`.
- Yaw the drone over a static pad → the pad heading in `N` stays **unchanged**, while the pad direction in `B` rotates opposite to the yaw.

**Time base (decided):**
- All timing on the companion computer uses the ROS clock: wall time on the Pi, `/clock` sim time in SITL.
- Sensor messages are stamped on receipt (§4).
- `/fmu/out/*` messages are **also stamped on receipt** into short ring buffers (attitude, local position/velocity), because PX4's own timestamps use a different clock (boot-time µs).
- Interpolation happens in that common ROS time.
- The constant transport latencies (Kipa ~3 ms, XRCE serial link) are parameters, calibrated in the moving-pad SITL and from flight logs.

---

## 6. Measurement gating (decided structure, thresholds tuned from logs)

The sensor never says "invalid", so `landing_core` decides itself.

| Check | Rule (starting value) | Why |
|---|---|---|
| Staleness | Pose older than 30 ms at use → ignore | Output simply stops during relocalization |
| Variance | √max(var_x,y,z) ≤ **5 cm** and √max(var_h,p,r) ≤ **2°** | Variance reached 15–89 cm in real failures |
| Freeze | ≥ 3 consecutive bit-identical positions → reject | Real jitter is ~0.5 mm, so true repeats don't happen |
| Innovation | Mahalanobis χ² gate (99 %) against the estimator prediction | Catches 13–35 cm relock jumps |
| Relock settle | After any gap > 0.2 s, require **20 consecutive** samples passing the above before re-trusting | Jumps happen right after relock |
| Lost | No accepted 6DOF sample for **0.3 s** → "6DOF lost" | Drives FSM transitions |

1668 bearings use the staleness and innovation gates. Bearings are ignored when 6DOF is trusted, except as a consistency check.

**Rejections caused by estimator drift (decided).** Sometimes 6DOF samples pass the variance, freeze and staleness checks, agree with each other, and still fail the χ² gate. If that lasts for ≥ 20 consecutive samples (~50 ms), the *estimator* is the one that drifted, so it is **re-initialised from 6DOF**.
- This is only allowed above the COMMIT height. Below it no 6DOF exists anyway.
- An early task replays the indoor log's relock events to confirm which side was wrong: the pose before the jump or the pose after it.

---

## 7. Pad estimator (decided)

- A Kalman filter on the **pad position relative to the drone**, in NED axes.
- **State:** `r` (3) = pad minus drone, and pad velocity `v_pad` (3).
- **Prediction:** `ṙ = v_pad − v_drone`, where `v_drone` comes from `vehicle_local_position_v1` (vx, vy, vz), interpolated to the stamp.
  - Using EKF *velocity* rather than *position* keeps GPS position drift and EKF position resets out of the loop.
  - Velocity resets are handled via the `v*_reset_counter` fields.
- **Measurements:**
  - 6DOF: `r_N(t)`, with covariance from the reported variances. Set a floor of ≥ 1 cm, because the reported σ is accuracy, not jitter.
  - 1668 bearing: the same quantity with large covariance.
- **Process model:**
  - Static pad: `v_pad` held at ~0 with small process noise. Keep it non-zero so that drone-velocity bias is absorbed.
  - Moving pad: constant velocity with tunable acceleration noise.
- Latency: a fixed sensor-latency parameter (start at 3 ms) is subtracted from the stamp. Tune it against the moving-pad sim, where 10 ms ≈ 5 cm at 5 m/s.
- The estimator is unit-tested against synthetic trajectories and against `falcon_driver` playback of real logs.

---

## 8. Landing state machine and control law (decided structure)

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> SEARCH : engaged (operator)
  SEARCH --> HOMING : 1668 bearing accepted
  SEARCH --> TRACK : 6DOF trusted
  HOMING --> TRACK : 6DOF trusted
  TRACK --> COMMIT : at commit height (sensor h ≈ 0.35 m) AND |e_xy| < 4 cm AND |v_rel_xy| < 0.10 m/s
  HOMING --> EXIT : at homing floor, no trusted 6DOF in 10 s
  SEARCH --> IDLE : PX4 leaves Offboard / disarm / failsafe
  HOMING --> IDLE : PX4 leaves Offboard / disarm / failsafe
  TRACK --> IDLE : PX4 leaves Offboard / disarm / failsafe
  RECOVER --> IDLE : PX4 leaves Offboard / disarm / failsafe
  COMMIT --> TOUCHDOWN : land detected / ground contact
  TOUCHDOWN --> [*] : disarmed
  HOMING --> RECOVER : 1668 lost 0.5 s
  TRACK --> HOMING : 6DOF lost, 1668 still accepted
  TRACK --> RECOVER : 6DOF + 1668 lost
  RECOVER --> HOMING : re-acquired 1668
  RECOVER --> TRACK : 6DOF trusted again
  RECOVER --> EXIT : not re-acquired in 3 s
  SEARCH --> EXIT : timeout
  EXIT --> IDLE : command PX4 Hold
```

### Engagement
- **M-Demo:** the pilot takes off and positions the drone in Position mode within the homing envelope (≤ ~12 m altitude, ≤ ~15 m slant to the pad). They then engage with a single action: an RC switch to Offboard, or a QGC command.
- The node **always streams a hold-position setpoint while armed**, including in IDLE and after EXIT, so Offboard can always be engaged or re-engaged.
- **Engaged** means `vehicle_status_v1.nav_state == OFFBOARD` while armed. That event moves the FSM from IDLE to SEARCH.
- Leaving Offboard for any reason (pilot switch, PX4 failsafe, disarm) sends the FSM straight to IDLE.
- Re-engaging starts again from SEARCH. The pad estimate is kept only if it is fresh (< 1 s).
- **Pilot override has two paths:** the RC mode switch, and stick movement. For stick movement, `COM_RC_OVERRIDE` must include Offboard (§11).

### Per-state behaviour

| State | Behaviour |
|---|---|
| **SEARCH** | Hold position and altitude; wait for a signal. Times out → EXIT. |
| **HOMING** | Centre over the bearing estimate. Descend only inside the descent cone, and **never below the homing floor** (start: 5 m; the §9 outdoor small-LED range sets the final value). If no trusted 6DOF arrives within 10 s at the floor → EXIT. There is no bearing-only descent below the floor. |
| **TRACK** | Centre on 6DOF. Descend only inside the cone `|e_xy| < max(0.08 m, 0.2·h)` and while `|v_rel_xy|` is small; otherwise hold altitude and re-centre. **Never descend below the commit height** (sensor h ≈ 0.35 m, ~10 cm above the ~0.245 m 6DOF-loss height; the §9 close-range data sets the final value). Wait there until the COMMIT conditions hold. |
| **COMMIT** | The blind final ~0.25 m. Descend at a fixed rate (start 0.3–0.4 m/s). Horizontal command = estimator prediction + pad-velocity feed-forward. **No abort below this point**; that is why the entry conditions are strict. |
| **TOUCHDOWN** | On `vehicle_land_detected.landed`, command disarm. For the moving pad, the touchdown/disarm policy is decided in the M-Final design pass (open item O2). |
| **RECOVER** | Stop descending, climb at 0.5 m/s to regain the view, keep the last pad-velocity feed-forward. |
| **EXIT** | Command PX4 Hold (`AUTO_LOITER`) and return to IDLE, still streaming hold setpoints. The pilot takes over or re-engages. |

### Control law
- Velocity setpoints in NED at **50 Hz**: `v_cmd_xy = v_pad_xy + Kp·e_xy + Ki·∫e_xy` (saturated), plus a `v_cmd_z` profile per state.
- Yaw: hold yaw (static pad). Optionally align to the pad heading or the travel direction (moving pad).
- Gains, rates and limits are tuned in SITL first.

---

## 9. Measure first: outdoor characterisation (month 1, before tuning anything)

We only have indoor logs at ≤ 2.8 m, and the demo is outdoors. Before the controller is tuned, record outdoor `.bin` logs in daylight at the test site and analyse them with [`tools/falcon_log_analysis`](tools/falcon_log_analysis/README.md).

**Setup:** sensor on a pole or tripod looking down at the pad, connected to the Pi or a laptop through `falcon_driver` in `record` mode. Before the driver exists, use the SDK's `playback_record` example (set its CMake platform to `ubuntu`/`rpi64`).

**Sweeps:**
- **Height:** 0.5, 1, 2, 3, 4, 5, 6, 7, 8 m, centred and offset by half the field of view.
- **1668 range:** sensor tilted toward the pad at increasing distances up to ~25 m.
- **Light:** sun high and sun low; pad in shade and in full sun.
- **Close range:** the 0.10–0.40 m band, to confirm where 6DOF actually drops out with *this* pad.

**Outputs, which feed the fake sensor and the thresholds:**
- Small-LED and 1668 outdoor ranges.
- σ versus distance.
- Dropout and relock behaviour in sunlight.
- The real close-range lock limit.

---

## 10. Simulation (Gazebo + PX4 SITL)

> **Step-by-step build guide:** [`docs/superpowers/plans/2026-12-05-simulation-pipeline.md`](docs/superpowers/plans/2026-12-05-simulation-pipeline.md). It covers the exact packages, interfaces, tests, Gazebo setup and scenario runner, and was verified against the local PX4 v1.17 / Gazebo Harmonic install.

### World and models
- A pad model that matches §2: beacon markers plus a 1 × 1 m collision plate.
- `kipa_landing` world: PX4 default plus the pad at a known offset, with GPS origin at the GEC Goa home (15.42734419, 73.9815321, 121 m).
- Moving-pad world: built on PX4's existing `moving_platform` world/model and its `moving_platform_controller` plugin, with the pad attached to the platform.
- Launch with `PX4_GZ_WORLD=<world> make px4_sitl gz_x500`. World and model files live in this repo; making them visible to PX4 (symlink or resource path) is left to the builder.

### Disturbances
- The stock `windy` world does **not** move the drone.
- Use the `ApplyLinkWrench` system (already loaded) for gust forces, or add the WindEffects system with `enable_wind`. Verify the effect before relying on it.

### `fake_kipa_node`
- **Input:** ground truth from Gazebo via `ros_gz_bridge` (`/clock`, model poses), with `use_sim_time`.
- **Output:** the **same topics and message types** as `falcon_driver`.

| Behaviour | Model (initial values from the indoor log, replaced by §9 outdoor numbers) |
|---|---|
| Rate / latency | 380 Hz; 1-frame latency |
| Field of view | Radial cone, 60° nominal, detection fading out to ~65° |
| Range | Per beacon: small LEDs and 1668, with an outdoor scale factor; minimum distances |
| 6DOF availability | Only when ≥ 3 mapped beacons are visible and not collinear |
| 6DOF error | **Slow bias** (random walk, ~0.7 cm at < 1.2 m to ~2.5 cm at 2 m, scaled from measured points) **plus jitter** of ~0.5 mm. Reported variance mimics the real distribution, quantized in 2⁻¹⁶ steps. |
| Failure signature | On loss: **stop publishing**, *or* inflate variance and freeze, then **jump 10–35 cm on relock**. Relocalization takes ~3 s. `valid` stays 1. Random degradation episodes can be injected via a service. |
| Relative angles | All visible beacons including 1668, ~0.7 mrad noise. Intensity and width are cosmetic; logic must not depend on them. |

The fake sensor is accepted when its output, run through `tools/falcon_log_analysis` (exported to the same CSV format), shows rate, σ-versus-distance and failure statistics comparable to the real logs.

### SITL validation matrix

Gate to hardware: 20 runs per row, all pass.

| # | Scenario | Pass |
|---|---|---|
| S1 | Static pad, nominal start, 4 initial yaws | Touchdown error < 10 cm, all on pad |
| S2 | Start at the edge of the homing envelope (12 m up, 15 m slant) | Completes |
| S3 | Injected dropouts at 3 m, 1 m and 0.4 m; injected relock jumps | Never descends on bad data; recovers or exits cleanly |
| S4 | Gust disturbance during TRACK and COMMIT | Cone gate holds altitude; still on the pad |
| S5 | Kill the landing node at random times | PX4 falls back per `COM_OBL_RC_ACT` (Hold) |
| S5b | RC loss mid-landing; pilot stick override mid-landing; pilot mode switch then re-engage | Return on RC loss; immediate override; the FSM resets to IDLE and lands cleanly after re-engage |
| S5c | 6DOF never trusted at the homing floor | EXIT to Hold after 10 s; no descent below the floor |
| S6 (M-Final) | Moving pad at 0.5, 1, 2, 3 m/s straight, then gentle turns | All on pad; record the maximum speed achieved |

---

## 11. Hardware integration

### Wiring and power
- **TELEM2 ↔ Pi:**
  - Pi pin 8 (TXD) → TELEM2 RX.
  - Pi pin 10 (RXD) ← TELEM2 TX.
  - Pin 6 GND.
  - Leave TELEM2 +5 V unconnected.
- **Power:** feed the Pi from its own 5 V / 5 A regulator (UBEC) on the power distribution board. The Kipa takes 5 V from the Pi's USB.
- **Kipa Ethernet** → the Pi's `eth0`. Use a static IPv4 /24 with IPv6 off (vendor guide), and turn Wi-Fi off during flights where possible.

### Pi software
- Ubuntu 24.04 Server, ROS 2 Jazzy, `MicroXRCEAgent`, and `net-tools`.
- A **sudoers rule allowing `/usr/sbin/arp` without a password** for the service user (fact-check C6).
- `systemd` units for:
  - the agent: `MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600`, with UART0 enabled on GPIO14/15 — verify the device name on the Pi 5;
  - `falcon_driver` in `record` mode;
  - the landing node, started but **not engaged** until the pilot engages it.
- Every flight logs three things: the Kipa `.bin`, `ros2 bag` of `/falcon/*` and `/fmu/out/*`, and the PX4 ulog.

### PX4 parameters (Pixhawk 6X)

| Param | Value | Why |
|---|---|---|
| `UXRCE_DDS_CFG` | 102 (TELEM 2) | ROS 2 link |
| `SER_TEL2_BAUD` | 921600 | Default; confirm |
| `MAV_0/1/2_CONFIG` | **none** set to TELEM 2 | Avoid a port clash; check the 6X airframe defaults |
| `COM_OF_LOSS_T` | 0.5 s | Detect a dead node quickly |
| `COM_OBL_RC_ACT` | 5 (Hold) for the static pad | Default is Position mode. Over a **moving** pad Hold freezes over a moving roof, so the M-Final value (e.g. 3 = Return, which climbs first) is decided with O2. |
| `COM_RCL_EXCEPT` | 0 | Never ignore RC loss; an RC pilot is always present |
| `NAV_RCL_ACT` | 2 (Return), set explicitly | Action on RC loss in any mode, including Offboard. Return climbs to the RTL altitude first. |
| `COM_RC_OVERRIDE` | include the Offboard bit (value 3 = Auto + Offboard) | Pilot stick movement takes control back from Offboard |
| EKF2 | Defaults (GPS + baro) | No external vision (approach D not used) |

---

## 12. Field-test ladder (do not skip steps)

1. **Bench, props off:** both `/falcon/pose6dof` (~380 Hz) and `/fmu/out/vehicle_status_v1` stream on the Pi. The node streams setpoints; Offboard can be engaged and disengaged.
2. **Props-off sign test:** hold the drone 1.5 m above the pad.
   - Move it 1 m north → the commanded velocity points south.
   - Move it east → the commanded velocity points west.
   - Yaw it → the commanded NED velocity barely changes, and the pad heading in NED stays constant.
3. **Manual flight with recording:** fly in Position mode over the pad from 15 m down to 0.5 m. Offboard is **not** engaged. Replay the logs: are estimates stable, are the gates sensible, how far away does each stage acquire?
4. **Offboard hover-hold at 6 m** over the pad for 30 s (no descent), then the pilot takes back control.
5. **Descent to the commit height (~0.35 m), hold, and climb back out** — no touchdown.
6. **Full static landings** → **M-Demo**.
7. **Moving pad**, walking speed first (a cart pushed by hand), then the motorized platform or vehicle at increasing speed → **M-Final**.

**Pass criteria (agreed 2026-12-05):**
- **M-Demo:** 10 consecutive autonomous outdoor landings, each within 10 cm of the pad centre (tape-measured at the drone centre), in wind under about 5 m/s.
- **M-Final:** the same at the highest pad speed reached, with every landing fully on the pad.

---

## 13. Timeline (approximate)

| Window | Deliverables |
|---|---|
| **Dec, weeks 1–3** | Repo hygiene: `.gitattributes`/`.gitignore`, `ros2_ws/`, team setup script. `falcon_interfaces`. `falcon_driver` (playback works on a laptop, live on the Pi). `landing_core` transforms + tests. **Outdoor characterisation (§9).** **B spike.** |
| **Dec wk 4 – mid Jan** | `fake_kipa_node` matching the measured stats. Pad world. Gating, estimator, FSM and offboard wrapper. SITL matrix S1–S5 passing. |
| **mid Jan – early Feb** | Pi deployment, PX4 parameters, ladder steps 1–6. **M-Demo: static landing.** |
| **Feb – early Mar** | Moving-pad estimator tuning. Moving-pad world, S6. Switch the wrapper to B if the spike passed. Ladder step 7 at walking speed. |
| **Mar – early Apr** | Increase pad speed, hardening, rehearsals. **M-Final.** |

**Team and hardware status (2026-12-05):**
- **Team:** 5 members with similar skills.
- **Sensor:** the Kipa and beacons have run against a PC; the indoor `.bin` log came from that setup.
- **Pi 5:** set up, but not yet connected to the sensor or the flight controller.
- **Drone:** still being built.
- **Moving pad:** a trolley on wheels, pushed by hand (not motorized).

**Suggested workstreams for parallel work:**
1. Sensor and hardware: driver, Pi, outdoor logs.
2. Simulation: worlds, fake sensor.
3. Landing logic: core library and PX4 wrappers.

---

## 14. Repo and team conventions (decided)

- **Code location:** ROS 2 code lives in `ros2_ws/src/` in this repo.
- **px4_msgs:** each member keeps `~/Code/ws_px4` (`px4_msgs` `release/1.17`) as an underlay. A setup script records the exact steps (distrobox, Jazzy, agent, PX4 v1.17.0).
- **Line endings:** add `.gitattributes` (`* text=auto eol=lf`, binary types marked) and renormalize once, which clears the CRLF-only "modified" files.
- **`.gitignore`:** `build/ install/ log/ out/ __pycache__/` and flight logs.
- **Flight logs** (`.bin`, bags, ulogs) stay **out of git**, on a shared drive. Small reference logs can use Git LFS if needed.
- **Thresholds and gains** live in YAML under `landing_bringup/config/`, never hard-coded.

---

## 15. Left to the implementer

- Exact thresholds and gains, beyond the starting values above. Tune them from logs and SITL.
- Internal class structure of `landing_core`, the test framework (gtest suggested), and launch file details.
- Message field names in `falcon_interfaces`.
- The mechanism for making repo worlds and models visible to PX4.
- The `ros_gz_bridge` topic choice for ground truth.

## 16. Open items (need a team decision before M-Final work starts)

- **O1 Moving-pad approach:** how does the drone get within homing range of a *moving* pad? Options include the pilot flying alongside, the drone holding position while the vehicle drives under, or a GNSS on the vehicle sending its position.
- **O2 Moving-pad touchdown policy:** when to cut motors (disarm on contact vs keep idle thrust) and how the pad is fixed to the vehicle.
- **O3 Pad on vehicle:** its height above the ground and the clearance around it (sets the "all on pad" margin).
- **O4 Offboard-loss fallback over a moving pad:** Hold vs Return (see the `COM_OBL_RC_ACT` row in §11).
