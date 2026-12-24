Updated: 24/12/2026

# Autonomous Precision Landing — Design & Process

## 1. What we are building and why

A quadcopter (X500-class, Pixhawk 6X, Raspberry Pi 5 companion computer) lands itself on a landing pad marked with Sixdof IR beacons and seen by a downward-facing Sixdof **Kipa** sensor. The system covers sensor → estimator → landing controller → PX4. It is developed in Gazebo first and then flown outdoors at the GEC Goa test site.

| Milestone                              | When (approx.)             | Outcome                                                                                                                                   |
| -------------------------------------- | -------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------- |
| **M-Demo**                       | early Feb 2027 (~2 months) | Reliable autonomous landing on a **static** pad, outdoors                                                                           |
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
- **1668** is the High Power LED, driven at **4 A with no cone**, at ≈(0, −0.015, 0.29). It is **not** in the map (vendor rule).
- **The board is 0.75 × 0.75 m** and stands on wheels. The X500's skids are fully on it at any yaw while the drone's centre is less than **18 cm** from the pad's centre. The height of the board's top above the ground still has to be measured (the simulation assumes 0.15 m).

### Ranges

| Item                                 | Range                                                   | Status                             |
| ------------------------------------ | ------------------------------------------------------- | ---------------------------------- |
| Small LEDs                           | 0.15–8 m indoors; **~4.7–6.5 m outdoors**       | Vendor plots, unmeasured by us     |
| 1668 at 4 A                          | 21 m indoors; **~17 m outdoors**                  | Estimate, unmeasured               |
| 6DOF lock (needs ≥3 mapped beacons) | Lost below **~0.25 m** sensor height when centred | Corner beacons leave the 60° cone |
|                                      | No mapped beacon visible below ~0.17 m                  |                                    |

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
- Topic names: `vehicle_status_v1`, `vehicle_local_position_v1`, `vehicle_land_detected`, `vehicle_attitude`, `position_setpoint_triplet`.
- Every message to `/fmu/in/*` has `timestamp = 0`. PX4 then stamps it on receipt; other values can look too old.
- Messages can get lost, so requests to change the mode or to disarm are repeated until PX4 has done it.
- Local z = 0 is the height of the drone's body at rest, not the ground.
- After touch-down, PX4 takes about 3.6 s to report `landed` (measured in simulation). The motors run until then.
- **A failsafe does not show in the flight mode at first.** With the RC lost, PX4 holds for 5 s (`COM_FAIL_ACT_T`) before it returns, and `nav_state` says Hold. Only the `failsafe` flag tells. Any mode request in that time cancels the Return.

### Team and environment

- A multi-member team, mostly new to ROS 2/Gazebo.
- Dev environment: Fedora host + `px4` distrobox (Ubuntu 24.04), PX4 at `~/Code/PX4-Autopilot`, and `px4_msgs` (`release/1.17`) in `~/Code/ws_px4`.

---

## 3. Approaches considered

How the landing controller commands PX4:

|             | Approach                                                                                   | Trade-off                                                                                                                                                                | Decision                                                          |
| ----------- | ------------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------- |
| **A** | Plain ROS 2 **Offboard** node streaming velocity setpoints                           | Works on v1.17 today with no new libraries; full control; easy pad-velocity feed-forward. We own the safety logic, and QGC shows only "Offboard".                        | **Chosen for M-Demo**                                       |
| **B** | **Custom PX4 mode** via the PX4 ROS 2 Interface Library (`px4-ros2-interface-lib`) | Named mode in QGC, PX4 arming checks/failsafes, PX4 takes over if the node dies, can replace Land. Experimental library; v1.17 compatibility unconfirmed; more to learn. | **Spike in month 1; adopt for M-Final if the spike passes** |
| C           | PX4's built-in precision land fed with `landing_target_pose`                             | Needs a PX4 rebuild for the ROS 2 input; little control over descent; assumes a static target.                                                                           | Rejected (conflicts with the moving pad)                          |
| D           | Sensor as external-vision odometry into EKF2                                               | Feeds the estimator, not the controller; only useful GPS-denied.                                                                                                         | Not used (outdoors, GPS available)                                |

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
  OP["Operator<br/>/landing/start_approach"] --> W
  subgraph CTRL["Landing"]
    W["landing_offboard (A) → landing_mode (B)<br/>ROS 2 wrapper"] --> CORE["landing_core (C++ lib)<br/>GPS approach · measurement gating · pad estimator · FSM · control law"]
  end
  W <-->|/fmu/in/* · /fmu/out/*| AG["MicroXRCEAgent<br/>UDP 8888 (SITL) / serial ttyAMA0 921600 (Pi)"]
  AG <--> PX4["PX4 v1.17<br/>SITL + Gazebo  |  Pixhawk 6X"]
```

### Packages

All packages live in `ros2_ws/src/` in this repo. `px4_msgs` stays in the existing `~/Code/ws_px4` overlay, pinned to `release/1.17`, and is sourced before building `ros2_ws`.

| Package               | Lang                                    | Contents                                                                                                                                                                                             | State (2026-12-24)                                                    |
| --------------------- | --------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------- |
| `falcon_interfaces` | msg                                     | `Pose6Dof`, `RelativeAngle(Collection)`, `FieldOfViewReport`, `Heartbeat` (v2 fields), `StatusMessage`. Every streamed message gets a `std_msgs/Header`. Depends on nothing proprietary. | Built                                                                 |
| `falcon_driver`     | C++                                     | **New** thin node on SDK v2.0.1. It does **not** port `falcon_pkg`, which is v1-shaped throughout (fact-check §5). Details below.                                                     | **Not in this repo yet**                                        |
| `kipa_sim`          | C++                                     | `fake_kipa_node`, pad SDF models (static and on a moving platform), Gazebo worlds, `ros_gz_bridge` config.                                                                                       | Built, except the moving pad                                          |
| `landing_core`      | C++ (no ROS dependency except in tests) | Frame transforms, measurement gating, pad estimator, landing FSM, control law, GPS approach (`ApproachManager`). Unit-tested.                                                                      | Built                                                                 |
| `landing_offboard`  | C++                                     | Approach-A wrapper. `LandingController` (no ROS, unit-tested) joins the parts of `landing_core`; the node only converts messages.                                                                | Built                                                                 |
| `landing_mode`      | C++                                     | Approach-B wrapper (M-Final, if the spike passes).                                                                                                                                                   | Not started; the spike is open                                        |
| `landing_bringup`   | launch/yaml                             | `sim.launch.py`, `hardware.launch.py`, `replay.launch.py`; params: beacon map, mount transform, thresholds, gains. Also the automatic scenarios (§10).                                        | `sim.launch.py` and scenarios built; the other two launch files not |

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
- It passes the sensor's data on as they are, also bad ones. Deciding what to trust is the landing node's job (§6).

**Topics.** They must be exactly those of `kipa_sim/fake_kipa_node`, so that the landing node runs unchanged on the drone:

| Topic                       | Message                     | QoS               | `frame_id`    |
| --------------------------- | --------------------------- | ----------------- | --------------- |
| `/falcon/pose6dof`        | `Pose6Dof`                | `SensorDataQoS` | `pad_map`     |
| `/falcon/relative_angles` | `RelativeAngleCollection` | `SensorDataQoS` | `kipa_sensor` |
| `/falcon/fov_report`      | `FieldOfViewReport`       | `SensorDataQoS` | `kipa_sensor` |
| `/falcon/heartbeat`       | `Heartbeat`               | reliable          | –              |
| `/falcon/status`          | `StatusMessage`           | reliable          | –              |

**First milestone:** replaying `Raw/falcon_log.bin` on a laptop gives about 380 messages per second on `/falcon/pose6dof`, and `landing_offboard_node` accepts them. The file is not in git; ask for a copy.

**`playback` mode** replays any `.bin` into ROS topics on a laptop with no hardware. Use it for estimator tests and for reviewing flight logs.

**`record` mode** is on for every real flight, writing `flight_YYYYMMDD_HHMMSS.bin`.

---

## 5. Frames and transforms (decided)

| Frame         | Definition                                                                                                                           |
| ------------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| `M` pad map | Origin at the pad centre. Beacons in the x–z plane, **+y into the pad**. +z_M points toward 1664/1665/1668 (the pad "front"). |
| `S` sensor  | +x right, +y boresight (out of the lens), +z = x × y                                                                                |
| `B` body    | PX4 FRD                                                                                                                              |
| `N` local   | PX4 local NED (from `vehicle_local_position_v1`)                                                                                   |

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
   - Static pad: pad altitude = the 6DOF-derived value once seen in this flight. Before that: the home altitude (local z when PX4 arms on the ground) plus the measured height difference `pad_below_home_m` (§11).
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
- When PX4 resets its position, height or heading estimate, everything we have stored in that frame (held position, yaw, pad altitude) is moved along.
- The constant transport latencies (Kipa ~3 ms, XRCE serial link) are parameters, calibrated in the moving-pad SITL and from flight logs.

---

## 6. Measurement gating (decided structure, thresholds tuned from logs)

The sensor never says "invalid", so `landing_core` decides itself.

| Check         | Rule (starting value)                                                                                                                                     | Why                                                  |
| ------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------- |
| Staleness     | Pose older than 30 ms at use → ignore                                                                                                                    | Output simply stops during relocalization            |
| Variance      | ⏳ √max(var_x,y,z) ≤ **max(5 cm, 3 cm per metre of distance)**, and √max(var_h,p,r) ≤ **2°**                                             | Variance reached 15–89 cm in real failures          |
| Freeze        | ≥ 3 consecutive bit-identical positions → reject                                                                                                        | Real jitter is ~0.5 mm, so true repeats don't happen |
| Innovation    | Mahalanobis χ² gate (99 %) against the estimator prediction                                                                                             | Catches 13–35 cm relock jumps                       |
| Relock settle | After any gap > 0.2 s, require **20** samples passing the above before re-trusting (as built, a rejected one in between does not restart the count) | Jumps happen right after relock                      |
| Lost          | No accepted 6DOF sample for **0.3 s** → "6DOF lost"                                                                                                | Drives FSM transitions                               |

1668 bearings use the staleness and innovation gates. Bearings are ignored when 6DOF is trusted, except as a consistency check. At most one is used every 40 ms: 380 per second would all carry the same error, and pull the estimate towards 1668.

**⏳ Why the variance limit grows with distance.** The sensor's normal variance does, too. A fixed 5 cm rejects every sample above about 3–4 m, but HOMING must not go below 5 m without 6DOF, so the drone could never get from HOMING to TRACK. In the indoor log, the scaled limit still rejects every bad sample, and fewer good ones (2.7 % instead of 6.2 %). The log ends at 2.8 m, so the value at 5 m is an estimate until §9.

**After a long gap, the settle rule is the only protection against a relock jump.** After 3 s without data the estimate is so uncertain that the innovation check lets a 35 cm jump pass.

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
  - Over a gap, all PX4 velocities are integrated. "Latest velocity × length of the gap" makes a static pad look as if it moved.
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
  IDLE --> SEARCH : engaged (Offboard)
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
  COMMIT --> RECOVER : ⏳ blown more than 10 cm off the centre, sensor never yet below 0.15 m
  COMMIT --> IDLE : PX4 leaves Offboard / disarm / failsafe
  TOUCHDOWN --> IDLE : disarmed, or PX4 leaves Offboard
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

There are two ways to get the drone above the pad. Both end with PX4 in Offboard, and the landing itself is the same.

- **Pilot-flown:** the pilot takes off and positions the drone in Position mode within the homing envelope (≤ ~12 m altitude, ≤ ~15 m slant to the pad). They then engage with a single action: an RC switch to Offboard, or a QGC command.
- **⏳ GPS approach:** one start command brings the drone there from up to 100 m away. See the next subsection. The pilot-flown way stays as the fallback.

Rules for both:

- The node **always streams a hold-position setpoint**, including in IDLE and after EXIT, so Offboard can always be engaged or re-engaged. Until PX4 is armed **and** in Offboard, the held position follows the drone. Otherwise a drone that was carried away after a landing flies back when it is armed.
- **Do not arm in Offboard:** take off first, then switch.
- **Engaged** means `vehicle_status_v1.nav_state == OFFBOARD` while armed. That event moves the FSM from IDLE to SEARCH.
- Leaving Offboard for any reason (pilot switch, PX4 failsafe, disarm) sends the FSM straight to IDLE.
- Re-engaging starts again from SEARCH. The pad estimate is kept only if it is fresh (< 1 s). After EXIT, PX4 must have left Offboard once before the node starts again.
- **Pilot override has two paths:** the RC mode switch, and stick movement. For stick movement, `COM_RC_OVERRIDE` must include Offboard (§11).

### ⏳ GPS approach (new)

PX4 flies the drone to 10 m above the pad's GPS position in its own Hold mode. There our node requests Offboard, and SEARCH begins. GPS only has to bring 1668 into view; from there the Kipa steers. 

- **Start:** the service `/landing/start_approach`. It refuses, and says why, unless the drone is flying in Hold, at least 5 m above the pad and at most 100 m away from it, with good GPS and with the pad's position set.
- **Switch to Offboard:** after 1 s without a break within 1 m sideways and 1 m in height, slower than 0.5 m/s, and only if PX4 has confirmed our target.
- **The pilot always wins.** The node sends nothing more as soon as PX4 leaves Hold, reports a target that is not ours (Pause or "Go to location" in QGC), or is in a failsafe.
- **Selecting Hold does not stop an approach,** because PX4 is already in Hold. Change the mode, or press Pause. The drone flies up to 4 m further before it stops.
- **If our node dies on the way,** PX4 finishes the flight and hovers above the pad.
- **If the pad is not in view on arrival,** SEARCH times out and PX4 stays in Hold.

### Per-state behaviour

The values are the ones used in simulation (`landing.yaml`).

| State               | Behaviour                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               |
| ------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **SEARCH**    | Hold position and altitude; wait for a signal. Times out after 30 s → EXIT.                                                                                                                                                                                                                                                                                                                                                                                                                            |
| **HOMING**    | Centre over the bearing estimate. Descend (at most 1 m/s) only inside the descent cone, and **never below the homing floor** (start: 5 m; the §9 outdoor small-LED range sets the final value). If no trusted 6DOF arrives within 10 s at the floor → EXIT. There is no bearing-only descent below the floor.                                                                                                                                                                                   |
| **TRACK**     | Centre on 6DOF. Descend (0.1–0.8 m/s) only inside the cone `                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| **COMMIT**    | The blind final ~0.25 m. Descend at 0.35 m/s. Horizontal command = estimator prediction + pad-velocity feed-forward. **Losing the sensor never aborts it**; that is why the entry conditions are strict, and need fresh data. ⏳ **One exception:** if the estimate says that the drone is more than 10 cm off the centre, it climbs (RECOVER) and lands again. Once the sensor has been below 0.15 m, it no longer climbs: that close to the pad, the climb would be an unwanted take-off. |
| **TOUCHDOWN** | On `vehicle_land_detected.landed`, command disarm until PX4 has done it. Keep commanding a slow descent until then: PX4 takes a position hold for a take-off, and refuses to disarm. For the moving pad, the touchdown/disarm policy is decided in the M-Final design pass (open item O2).                                                                                                                                                                                                            |
| **RECOVER**   | Stop descending, climb at 0.5 m/s to regain the view, keep the last pad-velocity feed-forward.                                                                                                                                                                                                                                                                                                                                                                                                          |
| **EXIT**      | Command PX4 Hold (`AUTO_LOITER`) until PX4 has left Offboard, and return to IDLE, still streaming hold setpoints. The pilot takes over or re-engages.                                                                                                                                                                                                                                                                                                                                                 |

**Descend only on fresh data (HOMING and TRACK).** "6DOF lost" is declared after 0.3 s, which is up to 24 cm of descent on bad data. The drone therefore stops descending as soon as the newest accepted sample is older than 60 ms.

**⏳ Why COMMIT may climb.** With "no abort", an 8 N gust at the start of COMMIT pushed the simulated drone off the pad, and it crashed beside it, although the estimator knew that it was 39 cm off. With the climb, all S4 flights landed on the pad.

### Control law

- Velocity setpoints in NED at **50 Hz**: `v_cmd_xy = v_pad_xy + Kp·e_xy + Ki·∫e_xy` (saturated), plus a `v_cmd_z` profile per state.
- Yaw: hold yaw (static pad). Optionally align to the pad heading or the travel direction (moving pad).
- Values tuned in SITL: `Kp` 1.0, `Ki` 0.1, correction limited to 2 m/s. All gains, rates and limits are in `landing_bringup/config/landing.yaml`.

---

## 9. Measure first: outdoor characterisation (month 1, before tuning anything)

**Still open (2026-12-24): there is no outdoor log in this repo yet.** The simulation passes, but its sensor ranges are estimates, so this measurement decides how much the results are worth.

We only have indoor logs at ≤ 2.8 m, and the demo is outdoors. Before the controller is tuned, record outdoor `.bin` logs in daylight at the test site and analyse them with [`tools/falcon_log_analysis`](tools/falcon_log_analysis/README.md).

**Setup:** sensor on a pole or tripod looking down at the pad, connected to the Pi or a laptop through `falcon_driver` in `record` mode. Before the driver exists, use the SDK's `playback_record` example (set its CMake platform to `ubuntu`/`rpi64`).

**Sweeps:**

- **Height:** 0.5, 1, 2, 3, 4, 5, 6, 7, 8 m, centred and offset by half the field of view.
- **1668 range:** sensor tilted toward the pad at increasing distances up to ~25 m.
- **Light:** sun high and sun low; pad in shade and in full sun.
- **Close range:** the 0.10–0.40 m band, to confirm where 6DOF actually drops out with *this* pad.

**Outputs, and what each one decides:**

| Measured                                                                            | Decides                                                                                                                           |
| ----------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| Outdoor range of 1668 (estimate: 17 m)                                              | The height of the GPS approach (10 m). Below about 12 m of range, it must come down.                                              |
| Outdoor range of the small LEDs (estimate: 5.8 m)                                   | The homing floor (5 m). It must be inside this range.                                                                             |
| σ versus distance, per axis, at 3–8 m                                             | The variance limit in §6. Choose the homing floor so that at least 99 % of the good samples pass there.                          |
| Dropout and relock behaviour in sunlight                                            | The failure model of the fake sensor                                                                                              |
| The real close-range lock limit                                                     | The commit height (0.35 m)                                                                                                        |
| ⏳ GPS position of the pad, measured several times on one day and on different days | Whether the GPS approach reliably brings 1668 into view. An error of up to about 13 m is acceptable, if 1668 really reaches 17 m. |

**Then:** put the numbers into the `fake_kipa_node` section of `landing.yaml` and into `kipa_sim/sensor_model.hpp`, repeat the fidelity check (`kipa_sim/FIDELITY.md`), and fly the scenarios of §10 again.

---

## 10. Simulation (Gazebo + PX4 SITL)

> **How to run it:** [`ros2_ws/README.md`](ros2_ws/README.md). **Results:** [`sim_runs/README.md`](sim_runs/README.md). **How it was built:** the [plan](docs/superpowers/plans/2026-12-05-simulation-pipeline.md) and the [worklog](docs/sim/sima-approach-a-worklog.md), which lists every deviation.

### World and models

- **Pad model** `kipa_pad`: looks like the real pad, with beacons as in §2 and a 0.75 × 0.75 m board to land on.
- **Worlds:** `kipa_landing` (grey floor) and `gec_goa` (the same, with a satellite photo of the field). GPS origin at the GEC Goa home (15.42734419, 73.9815321, 121 m).
- **Moving-pad world (not built yet):** a trolley model with its own speed command. PX4's `moving_platform` starts to move as soon as the world loads, and cannot be steered from a scenario.
- **Launch:** `start_world.sh`, then `start_px4.sh`, then `ros2 launch landing_bringup sim.launch.py`. PX4 runs in a folder of its own, so its source tree and your saved parameters stay as they are.

### Disturbances

- The stock `windy` world does **not** move the drone.
- Gusts use the `ApplyLinkWrench` system: a force on the drone, for example 8 N for 2 s in S4. There is no steady wind in any scenario yet.

### `fake_kipa_node`

- **Input:** ground truth from Gazebo via `ros_gz_bridge` (`/clock`, model poses), with `use_sim_time`.
- **Output:** the **same topics and message types** as `falcon_driver`.

| Behaviour         | Model (initial values from the indoor log, replaced by §9 outdoor numbers)                                                                                                                                                                                                                                      |
| ----------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Rate / latency    | 380 Hz; 1-frame latency                                                                                                                                                                                                                                                                                          |
| Field of view     | Radial cone, 60° nominal, detection fading out to ~65°                                                                                                                                                                                                                                                         |
| Range             | Per beacon, with an outdoor scale factor: small LEDs 5.8 m, 1668 16.9 m; minimum distances                                                                                                                                                                                                                       |
| 6DOF availability | Only when ≥ 3 mapped beacons are visible and not collinear                                                                                                                                                                                                                                                      |
| 6DOF error        | **Slow bias** (random walk, ~0.7 cm at < 1.2 m to ~2.5 cm at 2 m, scaled from measured points) **plus jitter** of ~0.5 mm. Reported variance mimics the real distribution, quantized in 2⁻¹⁶ steps.                                                                                               |
| Failure signature | On loss: **stop publishing**, *or* inflate variance and freeze, then **jump 10–35 cm on relock**. Relocalization takes ~3 s. `valid` stays 1. It fails by itself about once per minute of lock; faults can also be scheduled by height, or injected via the service `/kipa_sim/inject_fault`. |
| Relative angles   | All visible beacons including 1668, ~0.7 mrad noise. Intensity and width are cosmetic; logic must not depend on them.                                                                                                                                                                                            |

The fake sensor is accepted when its output, run through `tools/falcon_log_analysis` (exported to the same CSV format), shows rate, σ-versus-distance and failure statistics comparable to the real logs. **Passed on 2026-12-21** against the indoor log (`kipa_sim/FIDELITY.md`); beyond 2.3 m the fake sensor extrapolates.

### SITL validation matrix

**Gate to hardware: 10 runs per row on the final code, all pass.** S7 needs 5 runs per row (decided 2026-12-23).

| #            | Scenario                                                                                | Pass                                                                                                                                        | Flown so far                                  |
| ------------ | --------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------- |
| S1           | Static pad, nominal start, 4 initial yaws                                               | Touchdown error < 10 cm, all on pad                                                                                                         | 20/20, then 2/2                               |
| S2           | Start at the edge of the homing envelope (12 m up, 15 m slant)                          | On the pad                                                                                                                                  | 20/20, then 2/2                               |
| S3           | Injected failures at 3 m, 1 m and 0.4 m, each with a relock jump                        | On the pad, or exits cleanly. ⏳ Stops descending within 0.10 s (no data) or 0.25 s (bad data), and loses at most 30, 15 and 5 cm of height | 20/20, then 2/2                               |
| S4           | Gust of 8 N in TRACK and at the start of COMMIT                                         | Still on the pad                                                                                                                            | 20/20, then 2/2, with the ⏳ climb-out of §8 |
| S5           | Kill the landing node at random times                                                   | PX4 in Hold (`COM_OBL_RC_ACT`) within 1 s, no crash                                                                                       | 20/20, then 2/2                               |
| S5b          | RC loss mid-landing; pilot stick override mid-landing; pilot mode switch then re-engage | Return on RC loss; immediate override; the FSM resets to IDLE and lands cleanly after re-engage                                             | **Not done** (by hand, with QGC)        |
| S5c          | 6DOF never trusted at the homing floor                                                  | EXIT to Hold after 10 s; no descent below the floor (sensor never below 4.7 m)                                                              | 20/20, then 2/2                               |
| S6 (M-Final) | Moving pad at 0.5, 1, 2, 3 m/s straight, then gentle turns                              | All on pad; record the maximum speed achieved                                                                                               | Not built                                     |
| ⏳ S7a       | GPS approach from 60 m, from four sides                                                 | Touchdown error < 10 cm                                                                                                                     | 5/5                                           |
| ⏳ S7b       | The same, pad coordinates 5 m wrong                                                     | Touchdown error < 10 cm                                                                                                                     | 5/5                                           |
| ⏳ S7c       | The same, pad coordinates 30 m wrong                                                    | Ends in Hold, never below 8.5 m                                                                                                             | 5/5                                           |
| ⏳ S7d       | Return selected during the approach                                                     | PX4 stays in Return, no more commands from our node                                                                                         | 5/5                                           |
| ⏳ S7e       | Landing node killed during the approach                                                 | PX4 hovers above the pad (within 2 m), never below 8.5 m                                                                                    | 5/5                                           |
| ⏳ By hand   | GPS approach with QGC: Pause, a pad outside the geofence, take-over with the sticks     | The node never overrides PX4 or the pilot                                                                                                   | **Not done**                            |

- **"On the pad"** means less than 18 cm from the centre (⏳, see §2).
- **"20/20, then 2/2":** 20 runs on 2026-12-22, then 2 runs on 2026-12-23 after the GPS approach had been added. **The gate for S1–S5c is therefore still open:** they need 10 runs each on the final code.
- **Worst landing so far:** 10.0 cm from the centre with injected faults (S3), 5.4 cm without (S2).

### What the simulation does not show

- **Gusts just before or after touch-down.** The same 8 N starting 0.6 s later, or on the pad with the motors still running, blew the drone off the pad. See O2 (§16).
- **The real sensor outdoors.** Ranges and noise beyond 2.3 m are estimates (§9).
- **Real GPS.** The simulated one is right to within a few centimetres.
- **The home altitude (§5).** PX4's height is up to 2 m wrong at arming in simulation, so the simulation uses another reference (`pad_altitude_from_home: false`). The real rule is only covered by unit tests.
- **RC.** The simulation has none.

---

## 11. Hardware integration

### Wiring and power

- **TELEM2 ↔ Pi:**
  - Pi pin 8 (TXD) → TELEM2 RX.
  - Pi pin 10 (RXD) ← TELEM2 TX.
  - Pin 6 GND.
  - Leave TELEM2 +5 V unconnected.
- **Power:** feed the Pi from its own 5 V / 5 A regulator (UBEC) on the power distribution board. The Kipa takes 5 V from the Pi's USB.
- **Kipa Ethernet** → the Pi's `eth0`. Use a static IPv4 /24 with IPv6 off (vendor guide), and turn Wi-Fi off during flights where possible. (⏳ Starting the GPS approach from a laptop needs a network link to the Pi, so the two conflict: decision T5 in §16.)

### Pi software

- Ubuntu 24.04 Server, ROS 2 Jazzy, `MicroXRCEAgent`, and `net-tools`.
- A **sudoers rule allowing `/usr/sbin/arp` without a password** for the service user (fact-check C6).
- `systemd` units for:
  - the agent: `MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600`, with UART0 enabled on GPIO14/15 — verify the device name on the Pi 5;
  - `falcon_driver` in `record` mode;
  - the landing node, started but **not engaged** until the pilot engages it.
- Every flight logs three things: the Kipa `.bin`, `ros2 bag` of `/falcon/*`, `/landing/*`, `/fmu/out/*` and `/fmu/in/vehicle_command`, and the PX4 ulog.

### PX4 parameters (Pixhawk 6X)

| Param                | Value                                                  | Why                                                                                                                                                                   |
| -------------------- | ------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `UXRCE_DDS_CFG`    | 102 (TELEM 2)                                          | ROS 2 link                                                                                                                                                            |
| `SER_TEL2_BAUD`    | 921600                                                 | Default; confirm                                                                                                                                                      |
| `MAV_0/1/2_CONFIG` | **none** set to TELEM 2                          | Avoid a port clash; check the 6X airframe defaults                                                                                                                    |
| `COM_OF_LOSS_T`    | 0.5 s                                                  | Detect a dead node quickly                                                                                                                                            |
| `COM_OBL_RC_ACT`   | 5 (Hold) for the static pad                            | Default is Position mode. Over a **moving** pad Hold freezes over a moving roof, so the M-Final value (e.g. 3 = Return, which climbs first) is decided with O2. |
| `COM_RCL_EXCEPT`   | 0                                                      | Never ignore RC loss; an RC pilot is always present                                                                                                                   |
| `NAV_RCL_ACT`      | 2 (Return), set explicitly                             | Action on RC loss in any mode, including Offboard. Return climbs to the RTL altitude first.                                                                           |
| `COM_RC_OVERRIDE`  | include the Offboard bit (value 3 = Auto + Offboard)   | Pilot stick movement takes control back from Offboard                                                                                                                 |
| EKF2                 | Defaults (GPS + baro)                                  | No external vision (approach D not used)                                                                                                                              |
| `COM_FAIL_ACT_T`   | 5 s (default)                                          | How long PX4 holds before a failsafe acts. Our node sends nothing in that time.                                                                                       |
| `RTL_RETURN_ALT`   | 30 m (default for multicopters); check it for the site | Return climbs to this height first                                                                                                                                    |
| `MIS_TAKEOFF_ALT`  | 10 m                                                   | PX4's default of 2.5 m is too low: the pad is then out of view, and the GPS approach refuses to start below 5 m                                                       |
| Geofence             | Set it in QGC for every flight, with the pad inside    | PX4 refuses a GPS approach to a target outside it                                                                                                                     |

### Landing node parameters: simulation and drone

`landing.yaml` holds the values for the **simulation**. The drone gets its own copy. These must differ:

| Parameter                           | Simulation                 | Drone                                                                                                           |
| ----------------------------------- | -------------------------- | --------------------------------------------------------------------------------------------------------------- |
| `pad_altitude_from_home`          | `false`                  | `true`                                                                                                        |
| `pad_below_home_m`                | 0.077                      | Measured: the body's height at rest above the take-off ground, minus the pad top's height above the same ground |
| `mount_t_BS`                      | (0, 0, 0.127)              | Measured on the airframe                                                                                        |
| `pad_lat_deg`, `pad_lon_deg` ⏳ | Set in a copy for each run | Measured on the same day, with the same GPS receiver. 0, 0 means "not set", and every approach is refused.      |
| `approach_auto_offboard` ⏳       | `true`                   | `false` until ladder step 4b (§12) has passed                                                                |
| Ranges and noise (§9)              | Estimates                  | The `fake_kipa_node` section is not used on the drone                                                         |

---

## 12. Field-test ladder (do not skip steps)

0. **Simulation gate (§10):** S1–S5c 10 runs each on the final code, S7 5 runs each, and the checks by hand (S5b and the GPS approach). All ⏳ points in §16 are decided.
1. **Bench, props off:** both `/falcon/pose6dof` (~380 Hz) and `/fmu/out/vehicle_status_v1` stream on the Pi. The node streams setpoints; Offboard can be engaged and disengaged.
2. **Props-off sign test:** hold the drone 1.5 m above the pad.
   - Move it 1 m north → the commanded velocity points south.
   - Move it east → the commanded velocity points west.
   - Yaw it → the commanded NED velocity barely changes, and the pad heading in NED stays constant.
3. **Manual flight with recording:** fly in Position mode over the pad from 15 m down to 0.5 m. Offboard is **not** engaged. Replay the logs: are estimates stable, are the gates sensible, how far away does each stage acquire?
4. **Offboard hover-hold at 6 m** over the pad for 30 s (no descent), then the pilot takes back control.
   - **4b. ⏳ GPS approach without landing** (`approach_auto_offboard: false`). Pass: the drone hovers above the pad, 1668 is in view, and the pilot takes over without a problem, three times in a row. Skip it if the pilot flies the approach.
5. **Descent to the commit height (~0.35 m), hold, and climb back out** — no touchdown.
6. **Full static landings** → **M-Demo**.
7. **Moving pad**, walking speed first (a cart pushed by hand), then the motorized platform or vehicle at increasing speed → **M-Final**.

**Steps 4 and 5 need preparation:** the landing node has no tested setting yet for "hover, do not descend" or "stop at the commit height". Find the settings and fly both steps in simulation first.

**In every flight step:** take off first, then switch to Offboard. The RC pilot is ready to take over at any moment.

**Pass criteria (agreed 2026-12-05):**

- **M-Demo:** 10 consecutive autonomous outdoor landings, each within 10 cm of the pad centre (tape-measured at the drone centre), in wind under about 5 m/s.
- **M-Final:** the same at the highest pad speed reached, with every landing fully on the pad.

---

## 13. Timeline (approximate)

| Window                         | Deliverables                                                                                                                                                                                                                                                               | State on 2026-12-24, as far as this repo shows                                                                                                                            |
| ------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Dec, weeks 1–3**      | Repo hygiene: `.gitattributes`/`.gitignore`, `ros2_ws/`, team setup script. `falcon_interfaces`. `falcon_driver` (playback works on a laptop, live on the Pi). `landing_core` transforms + tests. **Outdoor characterisation (§9).** **B spike.** | Done: `ros2_ws/`, `falcon_interfaces`, `landing_core`. **Open: `falcon_driver`, outdoor characterisation, B spike,** `.gitattributes`, team setup script. |
| **Dec wk 4 – mid Jan**  | `fake_kipa_node` matching the measured stats. Pad world. Gating, estimator, FSM and offboard wrapper. SITL matrix S1–S5 passing.                                                                                                                                        | Done early, on branch `sima`. Open: S5b by hand, and the 10 final runs (§10).                                                                                          |
| **mid Jan – early Feb** | Pi deployment, PX4 parameters, ladder steps 1–6. **M-Demo: static landing.**                                                                                                                                                                                        | –                                                                                                                                                                        |
| **Feb – early Mar**     | Moving-pad estimator tuning. Moving-pad world, S6. Switch the wrapper to B if the spike passed. Ladder step 7 at walking speed.                                                                                                                                            | –                                                                                                                                                                        |
| **Mar – early Apr**     | Increase pad speed, hardening, rehearsals. **M-Final.**                                                                                                                                                                                                              | –                                                                                                                                                                        |

**In short:** the simulation is about three weeks ahead of this plan. What M-Demo needs most now are the sensor driver and the outdoor measurement.

### Next steps

| #  | Step                                                                                                                                                       | Workstream                | Needs      |
| -- | ---------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------- | ---------- |
| 1  | Checks by hand with QGC: S5b, Pause, geofence, take-over with the sticks. Steps in [`ros2_ws/README.md`](ros2_ws/README.md).                              | Simulation                | –         |
| 2  | Decide T1–T6 (§16). They can still change the code.                                                                                                      | Team                      | –         |
| 3  | `falcon_driver`: first playback of the indoor log on a laptop, then live on the Pi (§4)                                                                 | Sensor and hardware       | –         |
| 4  | Outdoor characterisation (§9). The SDK's own recorder is enough, it does not have to wait for the driver.                                                 | Sensor and hardware       | –         |
| 5  | Put the outdoor numbers into the fake sensor and the thresholds, and repeat the fidelity check                                                             | Simulation                | 4          |
| 6  | Fly ladder steps 4 and 5 in simulation, and choose the settings for them (§12)                                                                            | Simulation, landing logic | 2          |
| 7  | Prepare the drone: its own `landing.yaml` (§11), `hardware.launch.py`, the Pi's services                                                              | Landing logic, hardware   | 3          |
| 8  | Close the simulation gate: S1–S5c 10 runs each on the final code (about 65 minutes), S7 again if the code has changed. Then merge `sima` into `main`. | Simulation                | 1, 2, 5, 6 |
| 9  | Ladder steps 1–6 → **M-Demo**                                                                                                                      | Team                      | 7, 8       |
| 10 | B spike (2 days), and the moving pad once O1 is decided                                                                                                    | Simulation, landing logic | –         |

**Team and hardware status (2026-12-05, please update):**

- **Team:** 5 members with similar skills.
- **Sensor:** the Kipa and beacons have run against a PC; the indoor `.bin` log came from that setup. `falcon_driver` is with one team member (2026-12-24).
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
- **px4_msgs:** each member keeps `~/Code/ws_px4` (`px4_msgs` `release/1.17`) as an underlay. A setup script records the exact steps (distrobox, Jazzy, agent, PX4 v1.17.0); it is still to be written. `source ros2_ws/env.sh` then sets up a terminal.
- **Line endings (still open):** add `.gitattributes` (`* text=auto eol=lf`, binary types marked) and renormalize once, which clears the CRLF-only "modified" files.
- **`.gitignore`:** `build/ install/ log/ out/ __pycache__/` and flight logs.
- **Flight logs** (`.bin`, bags, ulogs) stay **out of git**, on a shared drive. Small reference logs can use Git LFS if needed.
- **Thresholds and gains** live in YAML under `landing_bringup/config/`, never hard-coded.

---

## 15. Left to the implementer

- Exact thresholds and gains, beyond the starting values above. Tune them from logs and SITL.

Settled while building:

- **Message fields:** see `ros2_ws/src/falcon_interfaces/msg/`.
- **Worlds and models:** `ros2_ws/env.sh` adds them to Gazebo's search path (`GZ_SIM_RESOURCE_PATH`).
- **Ground truth:** Gazebo's odometry plugin at 250 Hz. The usual pose topic only gives about 49 Hz.
- **Tests:** gtest and pytest; 344 tests on 2026-12-24.

## 16. Open items

### Before M-Demo

T1–T5 are the ⏳ points: built and tested in simulation, waiting for the team. T6 has no solution yet. The last column is a suggestion from the simulation work, for discussion.

| #            | Question                                                                                                                                                                                                                                     | If we say no                                                                                                    | Suggested                                                                                           |
| ------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------- |
| **T1** | May COMMIT climb out when the drone is blown more than 10 cm off the centre (§8)?                                                                                                                                                           | Set `commit_abort_exy_m: 0`. S4 then fails: the drone crashed beside the pad.                                 | Yes                                                                                                 |
| **T2** | May the variance limit grow with distance, 3 cm per metre (§6)?                                                                                                                                                                             | The homing floor must come down from 5 m to about 2–2.5 m, so the drone descends further on the bearing alone. | Yes, and check the value with the §9 data                                                          |
| **T3** | Are the S3 limits right: stop within 0.10 s or 0.25 s, lose at most 30, 15 and 5 cm (§10)?                                                                                                                                                  | Under 10 cm at 3 m needs about 0.3 m/s instead of 0.8 m/s, about 8 s more per landing.                          | Yes                                                                                                 |
| **T4** | Is "on the pad" less than 18 cm from the centre (§2)?                                                                                                                                                                                       | Choose another number; beyond 18.8 cm a skid can stand over the edge.                                           | Yes                                                                                                 |
| **T5** | Is the GPS approach part of M-Demo (§8)? If so, is a command from a laptop acceptable as the start signal? It needs a network link to the Pi at the field, while §11 wants Wi-Fi off. An RC switch avoids that, but still has to be built. | The pilot flies the drone to the pad, as first planned. Nothing else changes.                                   | Yes, if step 4b works in time. Start with the laptop.                                               |
| **T6** | What happens in wind at touch-down? A strong gust right before or after contact still blows the drone off the pad, because the motors run until PX4 reports `landed`, about 3.6 s later.                                                   | –                                                                                                              | Fly M-Demo in light wind (the pass criterion says under about 5 m/s), and solve it together with O2 |

### Before M-Final work starts

- **O1 Moving-pad approach:** how does the drone get within homing range of a *moving* pad? Options include the pilot flying alongside, the drone holding position while the vehicle drives under, or a GNSS on the vehicle sending its position. The GPS approach (§8) flies to a fixed point, so it does not solve this by itself.
- **O2 Moving-pad touchdown policy:** when to cut motors (disarm on contact vs keep idle thrust) and how the pad is fixed to the vehicle. Until PX4 reports `landed`, the drone stands on the pad with running motors for about 3.6 s.
- **O3 Pad on vehicle:** its height above the ground and the clearance around it (sets the "all on pad" margin).
- **O4 Offboard-loss fallback over a moving pad:** Hold vs Return (see the `COM_OBL_RC_ACT` row in §11).
