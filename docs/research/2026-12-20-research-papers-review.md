# Research papers review: what is useful for our landing design

**Date:** 2026-12-20
**Scope:** the 7 PDFs in `Research_Papers/`, compared against `process.md` §5–§10 and §16.
**Status:** proposals only. Nothing in `process.md` or the sim plan has been changed. Every recommendation below needs a team decision.

## Bottom line

- **None of the papers suggests replacing our design for M-Demo** (static pad). Each piece of it is something these papers also use:
  - a staged descent with a strict commit point;
  - a Kalman filter on the pad's relative position;
  - pad-velocity feed-forward;
  - a cone-shaped "safe to descend" region;
  - climbing to re-acquire the pad.
- **The papers matter most for M-Final** (moving trolley). Two strong lessons:
  1. **Sudden pad acceleration and deceleration is what breaks simple landing controllers**, not constant speed. A hand-pushed trolley stops, starts and turns. Our SITL matrix (S6) only tests constant speeds and gentle turns.
  2. **The platform-velocity estimate is the bottleneck.** Its accuracy and delay decided success in the strongest paper (Byun 2025).
- **Our measurement gating (§6) has no counterpart in any of the papers.** They handle the pad going *missing*. None handles a sensor that keeps reporting plausible but wrong data (freezes, relock jumps), which is the Kipa's real failure mode. Keep §6 as designed.
- **The advanced controllers are not worth adopting now.** That covers MPC, sliding-mode, adaptive control and image-based visual servoing (IBVS). Each needs either a solver or lower-level control than the PX4 velocity setpoints we use, and they were mostly shown on camera-based systems with problems we don't have.

## Summary table

| # | Paper | What they did | Tested pad speed | Relevance to us |
|---|---|---|---|---|
| 1 | Byun et al., *Vector Field-Based Robust Quadrotor Landing on a Moving Ground Platform*, Aerospace 2025 | PX4/Pixhawk 4 + Jetson + ROS; gimballed camera, fractal marker; descent path shaped by a "robust detectable region"; linear KF for pad velocity. Open-source code. | 0–4.3 m/s outdoors | **High** (M-Final) |
| 2 | Bhargavapuri et al., *Vision-based autonomous tracking and landing of a fully-actuated rotorcraft*, Control Eng. Practice 2019 | Tilt-rotor quad, ArUco compound marker, KF, adaptive law that estimates target velocity/acceleration, conical safe landing zone, minimum-acceleration descent. PX4/Pixhawk. | 0.5 m/s straight, circles; car at 15–20 km/h (tracking) | **Medium** (confirms our design) |
| 3 | Paris, Lopez, How, *Dynamic Landing … on a Moving Platform in Turbulent Wind*, ICRA 2020 (MIT) | EKF with a unicycle (turning) pad model, MPC trajectory, sliding-mode controller with a wind/drag model. Mocap for drone state. | 1 m/s with 4°/s turn | **Medium** (pad model idea) |
| 4 | Yang et al., *Robust Online Predictive Visual Servoing for Autonomous Landing of a Rotor UAV*, IEEE T-IV 2025 | MPC + IBVS with field-of-view constraints that account for drone tilt; two-stage descent speeds; PX4 SITL + field test on a 6-DOF deck simulator. | Ship/deck motion, not translation | **Medium-low** |
| 5 | Mu et al., *Autonomous Landing Guidance for Quad-UAVs Based on Visual Image and Altitude Estimation*, Drones 2025 | Nested ArUco, YOLOv4 detection, PnP + IMU altitude fusion, IBVS-PID, re-capture strategy. DJI Tello, processing on a ground station. | 0.5 m/s (sim), ~0.015 m/s (real) | **Low** |
| 6 | Uijt de Haag & Berth, *Relative Navigation and Docking of an sUAS and an UGV*, NATO STO-MP-SET-275 | GNSS/IMU/UWB/vision relative navigation for UAV–UGV docking; **simulation only**. | Simulated | **Low** (only for open item O1) |
| 7 | Feng et al., *Autonomous Takeoff and Landing UAV System for USV Platform*, IEEE 2022 | GPS far, IR thermal camera near; phased descent; mechanical capture (harpoon + net). | ≤ 0.25 m/s | **Low** (ideas for O2) |

## Per-paper notes

### 1. Byun et al. 2025 — vector-field landing (most relevant)

**What it is.**
- Setup: a Pixhawk 4 with PX4, a Jetson Xavier NX running ROS, a gimballed global-shutter camera and a 60 × 60 cm fractal marker on a wheeled platform.
- They define a **robust detectable region**: the set of drone positions, relative to the pad, from which the marker stays detectable given the camera FoV, gimbal range and the drone's maximum tilt.
- A **vector field** in polar coordinates around the pad keeps the drone inside that region:
  - away from the centre line, it mostly moves the drone sideways back toward it;
  - near the centre line, it mostly descends.
- A linear constant-velocity KF estimates the pad velocity, which feeds forward into the controller.
- Their loop ran at about 40 Hz with ~0.07 s perception delay.
- Code: `github.com/bwh1270/vector_field_landing`.

**Results.** Outdoor runs, 5 trials per speed:

| Pad speed | Touchdown error | Detection rate |
|---|---|---|
| static | 10.2 ± 1.6 cm | 97.2 % |
| 0–2 m/s | 17.1 ± 11.1 cm | 96.2 % |
| 2–4.3 m/s | 41.4 ± 13.7 cm | 94.9 % |

**Why it matters to us.**
- Their Gazebo baseline was pad-velocity feed-forward plus a fixed 0.2 m/s descent. That is close to our TRACK law.
  - In the easiest platform-speed scenario it succeeded in every trial.
  - In the harder scenario it had frequent detection failures, and it failed every trial once 0.02 s of sensor delay was added.
  - In the scenario where the **platform suddenly decelerated, it never landed**.
  - The vector field survived those cases because it stops descending and re-centres when the pad runs away.
- They name their main failure cause directly: **inaccurate and delayed pad-velocity estimates**, especially when the drone approached faster than the estimated pad speed.
- Our sensor has **no gimbal**. The Kipa cone tilts with the airframe, so we have *less* margin than they did. Accelerating to chase the pad tilts the cone away from it. Tilt is about atan(a/g), so 2 m/s² tilts the airframe by ~11°.
- They cut the motors when the relative height drops below 5 cm. Their height sensing was unreliable near touchdown, and land detection sometimes missed.

**Not applicable:** the gimbal, the fractal-marker vision pipeline, and the acceleration/attitude-level control. We command velocity setpoints.

### 2. Bhargavapuri et al. 2019 — fully-actuated rotorcraft

**What it is.**
- A tilt-rotor quadrotor, so roll and pitch stay at zero while it translates; this hardware isn't relevant to us.
- An ArUco compound marker of three sizes. **All three are referenced to one common origin, so switching between markers causes no jump.**
- A Kalman filter smooths the 20 Hz pose stream and bridges detection drop-outs.
- Their adaptive position law estimates the target's velocity and acceleration from relative position only. It uses the **autopilot's own EKF velocity** for the drone, instead of differentiating relative position.
- Descent follows a minimum-acceleration (cubic) height profile with a **non-zero final velocity of 0.3 m/s**, to spend less time in ground effect.
- A **conical safe-landing zone** gates descent. Leaving the cone resets the descent, and the drone climbs back to its start height.

**Why it matters to us.**
- It independently supports four of our choices:
  - predicting with the autopilot's velocity (`process.md` §7);
  - the cone gate (§8 TRACK);
  - a fixed, non-zero COMMIT descent rate (§8);
  - climb-to-recover (§8 RECOVER).
- In both their simulation and experiments, **PID without target-velocity information failed on moving targets**. Even at 0.5 m/s, PID tracking left the cone and triggered the failsafe. That is the reason our pad-velocity feed-forward term matters.
- The common-origin trick is a lesson for our HOMING → TRACK handover (recommendation R5).

**Not applicable:** the tilt-rotor hardware and control allocation.

### 3. Paris, Lopez, How 2020 — dynamic landing in turbulent wind

**What it is.**
- The pad state comes from an EKF with a **unicycle model**: position, speed, heading and turn rate. It assumes constant speed and turn rate.
- Measurements are 2 Hz simulated GPS far away, plus AprilTag detections close in, from a *front-facing* camera at ≤ 3.5 m.
- Trajectories come from MPC (CVXGEN):
  - minimum-jerk while acquiring the tag, then minimum-time inside the turbulent zone;
  - the terminal position is the pad **predicted ahead by the computation time**;
  - the terminal velocity equals the pad's velocity.
- A boundary-layer sliding controller with a measured drag model rejects leaf-blower turbulence.
- If no detection arrives for 0.8 s, the state machine returns to Search.
- Results: a static landing in 3.2 s after first detection, versus 27.2 s without the wind model. On a pad moving at 1 m/s and turning at 4°/s, the landing took 6.8 s.

**Why it matters to us.**
- Our M-Final pad model is constant-velocity (§7). The S6 scenarios include "gentle turns", and a person pushing a trolley turns it. A **turn-rate state** is the natural next model if the constant-velocity filter lags in turns (R2).
- Predicting the target ahead by the known latency is the same idea as our latency parameter (§7). It supports keeping that parameter and tuning it in SITL.

**Not applicable:** motion capture for drone state, the front-facing camera, and wind blowing *from the platform itself*. A hand-pushed trolley at walking speed creates no such wind field. The sliding controller also needs thrust-level control.

### 4. Yang et al. 2025 — robust MPC-IBVS

**What it is.**
- An MPC that outputs **body velocity commands to a Pixhawk**, the same interface level as our approach A.
- Its field-of-view constraint uses the **worst-case roll and pitch** the drone could reach. Without that, the tag left the real image when the drone tilted, even though it was "visible" in a level virtual image.
- Descent has two stages: about 0.8 m/s, then 0.4 m/s, with a smooth hand-over between them.
- On a short loss, it keeps the last command for N steps, then stops.
- Validated in PX4 + Gazebo SITL and on a 6-DOF deck motion simulator.

**Why it matters to us.**
- **The FoV margin must include tilt.** This applies directly to our fixed sensor at low height, where the cone footprint is small (R4).
- Stage-to-stage speed changes should be ramps, not steps (R3).
- Their hold-last-command bridge on short drop-outs is the same job our KF prediction does during the 0.3 s "6DOF lost" window. No change needed.

**Not applicable:** IBVS, because the Kipa gives a full 6DOF pose rather than image features. Also the MPC itself, which ran at 10 Hz with CppAD on a Xavier NX.

### 5. Mu et al. 2025 — nested ArUco + YOLO

**What it is.**
- A camera pipeline: a two-layer ArUco marker, YOLOv4 with a modified non-max suppression, PnP pose, and complementary filtering of PnP and IMU altitude.
- Guidance uses image-based PID.
- If the marker is lost, the drone hovers. If that fails, it climbs back to its start height and searches again.
- Motors are cut at 10 cm.

**Why it matters to us.**
- Mostly it doesn't: the Kipa replaces this whole vision pipeline.
- One useful observation: switching from the outer to the inner marker, whose centres are offset, caused **a visible jump in the horizontal and vertical velocity commands**. That is the same risk as our 1668-bearing → 6DOF handover (R5).

### 6. Uijt de Haag & Berth — GNSS/UWB relative navigation

**What it is.**
- A simulation study of the UAV–UGV separation vector from several sources: plain GPS, SBAS, carrier-smoothed code, raw-GNSS double differences, UWB ranging, and UWB plus altimeter.
- The platform is very similar to ours: a Holybro S500 with PX4, a Raspberry Pi 4 and ROS 2.

**Why it matters to us.**
- It only bears on **O1, how the drone gets within homing range of a moving pad**.
- Subtracting two standalone GPS positions gives **metre-level** separation error. That is fine for bringing the pad inside our homing envelope (≤ 15 m slant), but useless for landing.
- If O1 chooses "GNSS on the trolley", use it only for rendezvous and let the Kipa take over (R6).
- UWB ranging needed an altimeter, and acceptable geometry only below ~6–7 m. It isn't worth adding.

### 7. Feng et al. 2022 — UAV on an unmanned surface vessel

**What it is.**
- A phased landing:
  1. GPS at 10 m.
  2. Descend at 0.3 m/s to 6 m, then switch to the IR thermal camera.
  3. Descend at 0.2 m/s to 0.3 m and **hold** until the boat's attitude has been calm (< 10°) for 5 s.
  4. Descend at 0.6 m/s and cut the motors on contact.
- A harpoon and net mechanically capture the drone.
- Platform speed was limited to ~0.25 m/s by the thermal camera's low tracking rate.

**Why it matters to us.**
- Their "hold at 0.3 m until conditions are met, then commit" is the same structure as our TRACK → COMMIT.
- **Mechanical capture** (net/harpoon, or in our case Velcro, magnets or a lip) is an input to **O2, the moving-pad touchdown policy**. On a moving pad, bounce-off after contact is a real risk (R7).

## Recommendations (for team decision)

Ordered by value. Each says which milestone it affects and which `process.md` section it would change.

| ID | Recommendation | Milestone | Affects | Source papers |
|---|---|---|---|---|
| **R1** | **Add pad acceleration, deceleration and stop–start profiles to the moving-pad SITL**, not just constant speeds. For example: accelerate 0 → 1.5 m/s in 1 s, stop abruptly, restart, and turn while decelerating. Add them as S6 sub-rows, and make the moving-platform controller in Task 13 able to play them. | M-Final | §10 S6, sim plan Task 13 | Byun, Bhargavapuri, Paris |
| **R2** | Tune the KF pad-velocity process noise against R1's profiles. If the constant-velocity model lags in turns or stops, evaluate a turn-rate (unicycle/CTRV) model. Treat it as an experiment, not a default. | M-Final | §7 | Paris, Byun |
| **R3** | **Shape descent smoothly instead of on/off.** Make `v_cmd_z` a continuous function that goes to zero as `|e_xy|` approaches the cone edge and as `|v_rel_xy|` grows. Ramp `v_z` at state changes (HOMING → TRACK → COMMIT) rather than stepping it. This reduces jerk and oscillation at the cone boundary. | Both | §8 TRACK / control law | Byun, Yang, Bhargavapuri |
| **R4** | **Make the cone gate tilt-aware.** Near commit height, limit the horizontal acceleration command, which limits tilt, so the sensor cone doesn't swing off the beacons while correcting. In SITL, log tilt against 6DOF-loss events to confirm or reject this. | Both (mostly M-Final) | §8 control law limits | Yang, Byun |
| **R5** | **Make the HOMING → TRACK handover jump-free.** The 1668 beacon sits ~0.29 m from the pad centre (§5). If the offset isn't corrected before the first trusted 6DOF sample, the estimate and setpoint jump. Either correct the offset first, or rate-limit the setpoint change on handover. Add a unit or SITL check that the commanded velocity has no step at the handover. | M-Demo | §5, §7, §8 | Mu, Bhargavapuri |
| **R6** | If O1 chooses "GNSS on the trolley", use it **only for rendezvous** into the homing envelope. Expect metre-level relative error. | M-Final (O1) | §16 O1 | Uijt de Haag |
| **R7** | Inputs for O2 (touchdown policy): add a mechanical retention feature on the pad to stop bounce-off. Papers cut motors at 5–10 cm relative height, but our last ~0.25 m is blind, so we must rely on `vehicle_land_detected` or contact. Test land-detect latency on a moving pad in SITL. | M-Final (O2) | §16 O2, §8 TOUCHDOWN | Feng, Byun, Mu |
| **R8** | Keep the latency parameter and calibrate it in moving-pad SITL, as already planned. Byun's delay was 70 ms. Our Kipa delay is ~3 ms, so our main latency is the XRCE link and the setpoint loop. Measure those rather than assuming them. | M-Final | §5 time base, §7 | Paris, Byun |

**Not recommended now:**
- **MPC (Paris, Yang).** It needs an onboard solver and a lot of tuning, and nothing shows it is needed at trolley speeds. Revisit only if R1–R4 fail in SITL.
- **Sliding-mode or adaptive position control (Paris, Bhargavapuri).** These work at the thrust/attitude level. PX4 Offboard can take acceleration setpoints, so it would be possible later, but our KF plus feed-forward already supplies the target-velocity term these laws were built to estimate.
- **IBVS and marker/vision work (Yang, Mu, Byun's detection pipeline).** The Kipa gives a full 6DOF pose, so there are no image features to servo on.

## What the papers don't cover (our own risks)

- **Silent sensor failure.** No paper handles a sensor that keeps outputting confident, wrong data (frozen pose, relock jumps of 10–35 cm). Our §6 gate is the only defence, so S3 in SITL stays essential.
- **A blind final ~0.25 m with a fixed sensor.** The camera papers kept the marker visible down to a few cm, using nested or small markers and gimbals. Our COMMIT phase is blind by design, so its entry conditions carry more weight than in any paper.
- **A human-pushed platform.** Every paper's platform was a robot, a car or a motion simulator. Human pushing is less smooth, which is the reason for R1.

## Further reading (cited inside these papers; not yet read)

- Falanga et al., *Vision-based autonomous quadrotor landing on a moving platform*, SSRR 2017. Onboard-only; model-based target KF.
- Baca et al., *Autonomous landing on a moving vehicle with an unmanned aerial vehicle*, J. Field Robotics 2019. Car at 15 km/h; MPC.
- Borowczyk et al., *Autonomous Landing of a Multirotor Micro Air Vehicle on a High Velocity Ground Vehicle*, IFAC 2017. 50 km/h.
- Feng et al., *Autonomous Landing of a UAV on a Moving Platform using Model Predictive Control*, Drones 2018.
- Kalaitzakis et al., *Experimental Comparison of Fiducial Markers for Pose Estimation*, ICUAS 2020. Only useful as a reference for marker-accuracy numbers.
