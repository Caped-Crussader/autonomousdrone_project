# GPS Approach Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One start command makes the drone fly to the pad's GPS position in PX4 Hold, switch to Offboard above it, and land with the existing landing code.

**Architecture:** A new ROS-free class `ApproachManager` in `landing_core` decides what to send and when. `LandingController` feeds it PX4 data and passes its commands on; the node adds a service and a state topic. `LandingFsm` is not touched. The scenario tools learn to start an approach, so that five new SITL scenarios (S7a–e) can test it.

**Tech Stack:** C++17, Eigen, gtest, ROS 2 Jazzy, `px4_msgs` `release/1.17`, `std_srvs`; Python 3 (rclpy, pytest) for the scenario tools; PX4 v1.17 SITL with Gazebo Harmonic.

**Spec:** [`docs/superpowers/specs/2026-12-23-gps-approach-design.md`](../specs/2026-12-23-gps-approach-design.md). Read it first; section 4 lists the PX4 traps.

| Task | Result                                                              | Needs |
| ---- | ------------------------------------------------------------------- | ----- |
| 1    | The PX4 behaviour the design relies on is confirmed in SITL         | –    |
| 2    | `ApproachManager`, unit-tested                                    | 1     |
| 3    | `LandingController` and the PX4 messages                          | 2     |
| 4    | The node: service, state topic, parameters                          | 3     |
| 5    | The scenario tools can fly and judge an approach                    | 4     |
| 6    | Scenarios S7a–e, one flight each                                   | 5     |
| 7    | Batch of 55 flights (about 1.2 hours, unattended) and documentation | 6     |

## Global Constraints

- Work on branch `sima`. Run everything inside the distrobox: `distrobox enter px4`, then `source ros2_ws/env.sh`.
- Do not modify `~/Code/PX4-Autopilot`, `LandingFsm`, or what any existing test expects. Exceptions: `test_all_scenarios_are_there`, which lists the scenario files, and `test_shipped_scenario_has_the_planned_number_of_runs`, because S7 has 5 runs and the others 10.
- Without a start command, the landing node must behave exactly as before.
- Every message to `/fmu/in/*` has `timestamp = 0`. Subscribe to `/fmu/out/*` with `SensorDataQoS`.
- The approach sends its commands, 192 (`DO_REPOSITION`) and 176 (`DO_SET_MODE`, Offboard), only while the latest PX4 status says Hold, and 192 never on a timer. The existing Hold request after EXIT stays as it is.
- Thresholds live in `landing.yaml` under the names and values of the spec's parameter table, never in the code. When a test fails, fix the code, not the value.
- Build `RelWithDebInfo`: `cd ros2_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo`. `colcon test` exits 0 even when tests fail; only `colcon test-result --verbose` tells.
- While SITL flies, run nothing else (no build, no tests, no second distrobox).
- Commit messages follow the log (`landing_core: …`) and contain no AI attribution lines. Stage explicit paths. Add each task to `docs/sim/sima-approach-a-worklog.md` in the same commit: what was done, real outputs, every deviation.

## Review Focus

Cases the spec implies that are most likely to bite an operator. Each has a test.

1. The operator presses Pause or "Go to location" in QGC mid-approach: our node must not override it. (Task 2, `AStopOnTheWayIsNotOverridden`)
2. The link to PX4 drops while PX4 last said Hold: send nothing. (Task 3, `StalePx4StatusEndsTheApproachSilently`)
3. Latitude and longitude swapped or mistyped: refused, not flown to. (Task 2, `EveryStartCheckRefusesWithItsOwnReason`)
4. The start command is given twice, or again after a failure: no restart, no leftovers. (Task 2, `StartingTwiceChangesNothing`, `ANewStartAfterAFailureStartsClean`)
5. The approach starts right above the pad: it hands over instead of reporting "no progress". (Task 2, `StartingAboveThePadHandsOverAtOnce`)

---

### Task 1: Confirm PX4's behaviour in SITL

The spec's section 4 comes from reading source code. If one of these checks fails, stop and go back to the spec before writing any flight code.

**Files:**

- Create: `tools/sitl_headless/check_reposition.py`
- Modify: `tools/sitl_headless/README.md` (one table row, one command)

**Interfaces:**

- Consumes: `command_fields('arm' | 'takeoff' | 'offboard')` from `ros2_ws/src/landing_bringup/scripts/test_pilot.py`; `session.sh`, which starts the world, PX4 and the agent and then runs `PILOT_CMD`.
- Produces: nothing for later tasks except the confirmed facts.

- [ ] **Step 1: Write `check_reposition.py`**

It arms, takes off, waits for Hold (`nav_state` 4), and runs these checks in order. It prints `PASS` or `FAIL`, the name and the measured numbers for each, and exits 1 if any failed. Command 192 always has `param2 = 1`. Altitudes are above sea level: `ref_alt − z`.

| Check                  | Do                                                                              | Pass                                                                            |
| ---------------------- | ------------------------------------------------------------------------------- | ------------------------------------------------------------------------------- |
| `fly_to`             | 192 to 40 m north, same altitude, `param1` = 3, `param3`/`param4` = NaN   | Within 1 m of the target in 25 s; top speed 2.5–3.3 m/s; `nav_state` stays 4 |
| `hold_does_not_stop` | 192 back to the start; 4 s later 176 (`param1` 1, `param2` 4, `param3` 3) | 3 s later still faster than 2 m/s                                               |
| `pause_stops`        | 192 with every parameter except `param2` = NaN                                | 4 s later slower than 0.3 m/s and more than 5 m from the start point            |
| `geofence_is_silent` | 192 to 200 m north (`GF_MAX_HOR_DIST` is 80)                                  | `/fmu/out/vehicle_command_ack` says 192, result 0; moved less than 1 m in 4 s |
| `offboard_from_hold` | Stream a position hold at 50 Hz for 1 s, then 176 (`param1` 1, `param2` 6)  | `nav_state` 14 within 2 s                                                     |
| `status_rate`        | Measured over the whole flight                                                  | Longest gap between two `vehicle_status_v1` messages below 1.0 s              |

- [ ] **Step 2: Fly it** (about 3 minutes)

```bash
distrobox enter px4 -- env "PX4_EXTRA_ENV=PX4_PARAM_MIS_TAKEOFF_ALT=10 PX4_PARAM_GF_MAX_HOR_DIST=80" \
    PILOT_CMD="python3 $PWD/tools/sitl_headless/check_reposition.py" \
    tools/sitl_headless/session.sh reposition "0 0 0 0 0 0" "20 -20 0.15 0 0 0"
cat sim_runs/headless/reposition/pilot.log
distrobox enter px4 -- bash -c 'python3 tools/sitl_headless/check_ekf_gaps.py sim_runs/headless/reposition/px4/log/*/*.ulg'
```

Expected: six `PASS` lines, `pilot exit code 0`, and no EKF gaps. With EKF gaps the flight does not count: fly it again.

- [ ] **Step 3: Record and commit**

In the spec's section 4, replace "**None of this has been flown yet** …" with the date and the measured numbers.

```bash
git add tools/sitl_headless/check_reposition.py tools/sitl_headless/README.md docs/superpowers/specs/2026-12-23-gps-approach-design.md \
    docs/superpowers/plans/2026-12-23-gps-approach.md docs/superpowers/plans/2026-12-23-gps-approach/test_approach.cpp docs/sim/sima-approach-a-worklog.md
git commit -m "docs, tools: GPS approach design and plan; PX4 reposition behaviour confirmed in SITL"
```

---

### Task 2: `ApproachManager` in `landing_core`

**Files:**

- Create: `ros2_ws/src/landing_core/include/landing_core/approach.hpp`, `ros2_ws/src/landing_core/src/approach.cpp`
- Modify: `ros2_ws/src/landing_core/CMakeLists.txt` (add `src/approach.cpp` to the library and `test_approach` to the test list)
- Test: `ros2_ws/src/landing_core/test/test_approach.cpp`, moved from `docs/superpowers/plans/2026-12-23-gps-approach/`

**Interfaces:**

- Consumes: nothing.
- Produces, in namespace `landing_core`:

```cpp
// Metres north and east of the reference point. Same earth radius as PX4: 6371000 m.
Eigen::Vector2d latLonToNorthEast(double lat_deg, double lon_deg, double ref_lat_deg, double ref_lon_deg);

enum class ApproachState { OFF, FLY_TO_PAD, HANDOVER };
const char* toString(ApproachState s);  // "OFF", "FLY_TO_PAD", "HANDOVER"

struct ApproachConfig {  // names, values and meaning: the spec's parameter table
  double pad_lat_deg = 0.0, pad_lon_deg = 0.0;  // both 0: not set
  double approach_height_m = 10.0, approach_speed_m_s = 3.0, approach_max_distance_m = 100.0;
  double approach_min_height_m = 5.0, approach_eph_max_m = 3.0;
  double arrival_radius_m = 1.0, arrival_height_tol_m = 1.0, arrival_speed_m_s = 0.5, arrival_hold_s = 1.0;
  double progress_min_m = 1.0, progress_timeout_s = 5.0, approach_timeout_s = 90.0, handover_timeout_s = 5.0;
  double command_repeat_s = 0.5;  // Offboard requests; landing_controller passes its own value
  bool approach_auto_offboard = true;
};

struct ApproachInputs {
  double t = 0.0;
  bool armed = false, landed = false, hold_active = false, offboard_active = false;
  bool position_ok = false;  // valid, global, not dead-reckoning, fresh
  double eph_m = 0.0, ref_lat_deg = 0.0, ref_lon_deg = 0.0, ref_alt_m = 0.0;
  Eigen::Vector3d p_N = Eigen::Vector3d::Zero(), v_N = Eigen::Vector3d::Zero();
  std::optional<double> pad_z_N;  // local z of the pad top; nullopt: unknown
};

struct ApproachCommand {
  enum class Kind { FlyTo, Stop, RequestOffboard } kind = Kind::Stop;
  double lat_deg = 0.0, lon_deg = 0.0, alt_amsl_m = 0.0, speed_m_s = 0.0;  // FlyTo only
};

class ApproachManager {
 public:
  explicit ApproachManager(ApproachConfig c);
  std::string start(const ApproachInputs& in);  // "" = started, else the reason for refusing
  std::optional<ApproachCommand> step(const ApproachInputs& in);  // every tick; the command to send now
  ApproachState state() const;
  const std::string& reason() const;  // why it last ended; "" while running
};
```

- [ ] **Step 1: Move the test file into place and add it to CMake**

```bash
git mv docs/superpowers/plans/2026-12-23-gps-approach/test_approach.cpp ros2_ws/src/landing_core/test/
```

It holds 15 tests. They passed on a throwaway prototype, and each of six deliberately broken versions of it failed at least one.

- [ ] **Step 2: Build; expect it to fail** with `landing_core/approach.hpp: No such file or directory`
- [ ] **Step 3: Implement `approach.hpp` and `approach.cpp`**

What the tests leave open:

- `start()` checks in this order: already running, armed, landed, Hold, coordinates set, GPS (`position_ok` and `eph_m`; NaN counts as bad), pad altitude, distance, height. It only changes the state. The first `step()` sends `FlyTo`.
- `step()` in `FLY_TO_PAD`, in this order: Hold lost → timeout → GPS → first `FlyTo` → arrival → progress. The first check must come before anything that can send a command.
- The target is `(north, east, pad_z_N − approach_height_m)`, recomputed on every step. Its altitude above sea level is `ref_alt_m − pad_z_N + approach_height_m`.
- "Progress" means the smallest 3D distance so far has dropped by `progress_min_m`. Waiting inside the arrival zone never counts as a stall.
- A stall after any progress ends the approach without a command. Without any progress: one more `FlyTo`, then `Stop`.

- [ ] **Step 4: Build and test**

```bash
colcon build --packages-select landing_core --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select landing_core && colcon test-result --verbose
```

Expected: 0 failures, with `test_approach` running 15 tests.

- [ ] **Step 5: Commit** as `landing_core: ApproachManager, the GPS leg to the pad`

---

### Task 3: `LandingController` and the PX4 messages

**Files:**

- Modify: `ros2_ws/src/landing_offboard/src/landing_controller.hpp`, `landing_controller.cpp`, `px4_io.hpp`, `px4_io.cpp`
- Test: `ros2_ws/src/landing_offboard/test/test_landing_controller.cpp`, `test_px4_io.cpp` (add tests; leave the existing ones as they are)

**Interfaces:**

- Consumes: everything Task 2 produces.
- Produces, in namespace `landing_offboard`:

```cpp
// ControllerConfig gains:
landing_core::ApproachConfig approach;  // its command_repeat_s is overwritten with ControllerConfig's
double px4_stale_s = 1.5;               // approach only: older PX4 status or position counts as missing
// LocalPosition gains:
bool xy_global = false, z_global = false, dead_reckoning = false;
double ref_lat_deg = 0.0, ref_lon_deg = 0.0, ref_alt_m = 0.0, eph_m = 0.0;
// TickOutput gains:
std::optional<landing_core::ApproachCommand> approach_command;  // send now
landing_core::ApproachState approach_state = landing_core::ApproachState::OFF;
bool approach_changed = false;
std::string approach_reason;                                    // why it ended
// LandingController:
void onVehicleStatus(bool armed, bool offboard_active, bool hold_active = false);
std::string startApproach(double now);                          // "" = started, else the reason

// px4_io:
px4_msgs::msg::VehicleCommand makeFlyTo(double lat_deg, double lon_deg, double alt_amsl_m, double speed_m_s);
px4_msgs::msg::VehicleCommand makeStop();
px4_msgs::msg::VehicleCommand makeRequestOffboard();
```

- [ ] **Step 1: Write the failing `px4_io` tests**

```cpp
TEST(Px4Io, FlyToParams) {
  const auto c = makeFlyTo(15.42788378, 73.98171869, 130.9, 3.0);
  EXPECT_EQ(c.command, 192u);
  EXPECT_FLOAT_EQ(c.param1, 3.0f);
  EXPECT_FLOAT_EQ(c.param2, 1.0f);  // without it PX4 answers "unsupported"
  EXPECT_TRUE(std::isnan(c.param3) && std::isnan(c.param4));
  EXPECT_DOUBLE_EQ(c.param5, 15.42788378);  // double: a float could be 0.4 m off
  EXPECT_DOUBLE_EQ(c.param6, 73.98171869);
  EXPECT_FLOAT_EQ(c.param7, 130.9f);
  EXPECT_EQ(c.timestamp, 0u);
  expectCommandIds(c);
}

TEST(Px4Io, StopParams) {
  const auto c = makeStop();
  EXPECT_EQ(c.command, 192u);
  EXPECT_FLOAT_EQ(c.param2, 1.0f);
  for (const double p : {double(c.param1), double(c.param3), double(c.param4), c.param5, c.param6, double(c.param7)})
    EXPECT_TRUE(std::isnan(p));  // all NaN = "pause here"; a 0 would be a place in the Gulf of Guinea
  EXPECT_EQ(c.timestamp, 0u);
  expectCommandIds(c);
}

TEST(Px4Io, RequestOffboardParams) {
  const auto c = makeRequestOffboard();
  EXPECT_EQ(c.command, 176u);
  EXPECT_FLOAT_EQ(c.param1, 1.0f);
  EXPECT_FLOAT_EQ(c.param2, 6.0f);
  EXPECT_EQ(c.timestamp, 0u);
  expectCommandIds(c);
}
```

- [ ] **Step 2: Write the failing controller tests**

```cpp
// ---------------------------------------------------------------- GPS approach
namespace {
using landing_core::ApproachCommand;
using landing_core::ApproachState;

ControllerConfig approachCfg() {
  ControllerConfig k = cfg();                // pad top at local z = 0
  k.approach.pad_lat_deg = 15.42788378;      // 60 m north, 20 m east of the origin
  k.approach.pad_lon_deg = 73.98171869;
  return k;
}

LocalPosition globalAt(const Vector3d& p, const Vector3d& v = Vector3d::Zero()) {
  LocalPosition lp = lpAt(p, v);
  lp.xy_global = lp.z_global = true;
  lp.ref_lat_deg = 15.42734419;
  lp.ref_lon_deg = 73.9815321;
  lp.ref_alt_m = 121.0;
  lp.eph_m = 0.8;
  return lp;
}

// 50 Hz over (t0, t1]: attitude, position, PX4 status (Hold) and tick. Returns the ticks.
std::vector<TickOutput> hold(LandingController& c, double t0, double t1, const Vector3d& p, bool position = true,
                             bool status = true) {
  std::vector<TickOutput> outs;
  for (int k = 1; t0 + 0.02 * k <= t1 + 1e-9; ++k) {
    const double t = t0 + 0.02 * k;
    c.onAttitude(t, yawQ(0.0));
    if (position) c.onLocalPosition(t, globalAt(p));
    if (status) c.onVehicleStatus(true, false, true);
    outs.push_back(c.tick(t));
  }
  return outs;
}

int commands(const std::vector<TickOutput>& outs) {
  int n = 0;
  for (const auto& o : outs) n += o.approach_command.has_value();
  return n;
}
const Vector3d kStart(0, 0, -10), kAbovePad(60, 20, -10);
}  // namespace

TEST(Controller, WithoutAStartCommandTheApproachSendsNothing) {
  LandingController c(approachCfg());
  for (const auto& o : hold(c, 0.0, 5.0, kStart)) {
    EXPECT_FALSE(o.approach_command || o.vehicle_command);
    EXPECT_EQ(o.approach_state, ApproachState::OFF);
    EXPECT_FALSE(o.approach_changed);
  }
}

TEST(Controller, ApproachAltitudeUsesThePadAltitudeOfTheHomingStage) {
  // Home is latched at local z 0.8. A height reset of -1.5 m in flight moves it to -0.7, so the pad top
  // (0.5 m below the body at rest) is at -0.2: fly to 121 + 0.2 + 10 = 131.2 m above sea level.
  ControllerConfig k = approachCfg();
  k.pad_altitude_from_home = true;
  k.pad_below_home_m = 0.5;
  LandingController c(k);
  c.onLandDetected(true);
  c.onLocalPosition(0.0, globalAt(Vector3d(0, 0, 0.8)));
  c.onVehicleStatus(true, false, true);
  c.onLandDetected(false);
  hold(c, 0.0, 1.0, Vector3d(0, 0, -9.2));
  LocalPosition lp = globalAt(Vector3d(0, 0, -10.7));
  lp.z_reset_counter = 1;
  lp.delta_z = -1.5;
  c.onLocalPosition(1.02, lp);
  ASSERT_EQ(c.startApproach(1.02), "");
  const TickOutput o = c.tick(1.02);
  ASSERT_TRUE(o.approach_command);
  EXPECT_EQ(o.approach_command->kind, ApproachCommand::Kind::FlyTo);
  EXPECT_NEAR(o.approach_command->alt_amsl_m, 131.2, 1e-9);
  EXPECT_TRUE(o.approach_changed);
  EXPECT_EQ(o.approach_state, ApproachState::FLY_TO_PAD);
}

TEST(Controller, ApproachHandsOverToTheLandingFsm) {
  LandingController c(approachCfg());
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  EXPECT_EQ(commands(hold(c, 0.5, 1.0, kStart)), 1);
  const auto outs = hold(c, 1.0, 2.1, kAbovePad);
  ASSERT_TRUE(outs.back().approach_state == ApproachState::HANDOVER);
  EXPECT_EQ(outs.back().state, State::IDLE);
  c.onVehicleStatus(true, true, false);  // PX4 accepted Offboard
  const TickOutput o = c.tick(2.12);
  EXPECT_EQ(o.approach_state, ApproachState::OFF);
  EXPECT_EQ(o.state, State::SEARCH);
  EXPECT_FALSE(o.approach_command);
}

TEST(Controller, StalePx4StatusEndsTheApproachSilently) {
  // The last status said Hold, then the link dropped. The pilot may be flying by now.
  LandingController c(approachCfg());
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  hold(c, 0.5, 1.0, kStart);
  const auto outs = hold(c, 1.0, 20.0, kStart, true, false);
  EXPECT_EQ(commands(outs), 0);
  EXPECT_EQ(outs.back().approach_state, ApproachState::OFF);
  EXPECT_NE(c.startApproach(20.0).find("not in Hold"), std::string::npos);
}

TEST(Controller, StalePositionStopsTheApproach) {
  LandingController c(approachCfg());
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  hold(c, 0.5, 1.0, kStart);
  const auto outs = hold(c, 1.0, 4.0, kStart, false, true);
  ASSERT_EQ(commands(outs), 1);
  for (const auto& o : outs)
    if (o.approach_command) EXPECT_EQ(o.approach_command->kind, ApproachCommand::Kind::Stop);
  EXPECT_EQ(outs.back().approach_state, ApproachState::OFF);
}

TEST(Controller, ClockResetEndsTheApproachAndSaysSo) {
  LandingController c(approachCfg());
  hold(c, 100.0, 100.5, kStart);
  ASSERT_EQ(c.startApproach(100.5), "");
  hold(c, 100.5, 101.0, kStart);
  const auto outs = hold(c, 5.0, 6.0, kStart);  // the sim world was restarted
  EXPECT_EQ(commands(outs), 0);
  EXPECT_EQ(outs.front().approach_state, ApproachState::OFF);
  EXPECT_TRUE(outs.front().approach_changed);
}
```

- [ ] **Step 3: Build; expect it to fail** on the missing names
- [ ] **Step 4: Implement**

- `onVehicleStatus` has no time argument: use `t_last_call_` as the time of the status. `tick()` runs at 50 Hz, so that is at most 20 ms old.
- `position_ok` = `xy_valid && z_valid && v_xy_valid && xy_global && z_global && !dead_reckoning`, from a message not older than `px4_stale_s`. `hold_active` also requires a status that fresh.
- `pad_z_N` is `padAltitude()`.
- The time limits apply to the approach only. The landing path keeps using the data as it does today.
- Keep the last reported approach state across a clock reset, as `state_reported_` does.

- [ ] **Step 5: Build and test**

```bash
colcon build --packages-select landing_core landing_offboard --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select landing_core landing_offboard && colcon test-result --verbose
git diff --stat   # test files: only additions
```

Expected: 0 failures.

- [ ] **Step 6: Commit** as `landing_offboard: approach commands and hand-over in LandingController`

---

### Task 4: The node: service, state topic, parameters

**Files:**

- Modify: `ros2_ws/src/landing_offboard/src/landing_offboard_node.cpp`, `CMakeLists.txt` and `package.xml` (add `std_srvs`)
- Modify: `ros2_ws/src/landing_bringup/config/landing.yaml`, `ros2_ws/src/landing_bringup/package.xml` (add `std_srvs`)
- Test: `ros2_ws/src/landing_bringup/test/test_sim_launch.py`

**Interfaces:**

- Consumes: Task 3's `startApproach`, `TickOutput` fields and message builders.
- Produces:
  - service `/landing/start_approach` (`std_srvs/srv/Trigger`): `success`, and the refusal reason in `message`;
  - topic `/landing/approach_state` (`std_msgs/msg/String`, reliable, transient local): `FLY_TO_PAD`, `HANDOVER`, `OFF`, `OFF: <reason>`, or `OFF: refused: <reason>`. `OFF` is published once at start-up;
  - parameters of `landing_offboard_node`: every name in the spec's parameter table.

- [ ] **Step 1: Write the failing test:** a new part `approach` in `test_sim_launch.py`

Launch as in `part_plain`. No PX4 is running, so the start must be refused:

```python
def part_approach(b):
    """The start service answers, and says why it refuses. No PX4 here, so nothing may start."""
    run = b.run('ros2', 'launch', LAUNCH)
    ok, message = b.call_trigger('/landing/start_approach')  # new helper on the bench, 15 s timeout
    check('start_approach is refused without PX4', ok is False and 'not armed' in message, repr((ok, message)))
    state = b.latched_string('/landing/approach_state')      # new helper: the last message of a latched topic
    check('the refusal is on /landing/approach_state', state == 'OFF: refused: the drone is not armed', repr(state))
    run.stop()
```

`part_plain` already compares every parameter in `landing.yaml` with the running node, so the new ones are covered once they are in the file.

- [ ] **Step 2: Run it; expect the `approach` part to fail**

Run: `colcon test --packages-select landing_bringup --ctest-args -R test_sim_launch && colcon test-result --verbose`

- [ ] **Step 3: Implement**

- `landing.yaml`: a section `# ---- GPS approach` under `landing_offboard_node` with every parameter and value of the spec's table and a short comment each. Say at `pad_lat_deg` how to measure it, and that 0, 0 means "not set".
- Read all of them in `loadConfig()`, so that a misspelt name still stops the node.
- Fill the new `LocalPosition` fields from `vehicle_local_position_v1`, and pass `nav_state == NAVIGATION_STATE_AUTO_LOITER` as `hold_active`.
- A refusal is published only while the state is `OFF`, so that a second start command does not hide a running approach.
- Log every approach command, state change and refusal with `RCLCPP_INFO`.

- [ ] **Step 4: Build everything and run all tests**

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test && colcon test-result --verbose
```

Expected: 0 failures.

- [ ] **Step 5: Commit** as `landing_offboard: /landing/start_approach flies to the pad's GPS position`

---

### Task 5: The scenario tools

**Files:**

- Modify in `ros2_ws/src/landing_bringup/scripts/`: `test_pilot.py`, `landing_monitor.py`, `summarize.py`, `run_scenario.py`
- Test: the four matching files in `ros2_ws/src/landing_bringup/test/`

**Interfaces:**

- Consumes: the service and topic of Task 4.
- Produces, for the scenario files of Task 6:

```yaml
approach:                      # optional; without it a scenario flies as before
  pad_error_m: [[0, 0]]        # error of the pad's coordinates, metres [north, east]; taken in turn
  watch_s: 40                  # optional: no Offboard is expected; stop this long after the approach started
  take_over_at_s: [3, 15]      # optional: switch PX4 to Return this long after the start; number or [min, max]
  kill_node_at_s: [3, 15]      # optional: kill -9 the landing node, likewise
pass:                          # new rules
  nav_state_end: 5             # PX4's mode at the end (4 Hold, 5 Return)
  max_commands_after_takeover: 0
  final_distance_max_m: 2.0    # true horizontal distance to the pad centre at the end
```

```python
# test_pilot.py
PilotSequence(takeoff_alt_m, timeout_s=90.0, repeat_s=1.0, approach=False)
PilotSequence.step(t, ready, altitude_m, armed, nav_state, approach_started=False)   # may return 'approach'
# landing_monitor.py
LandingRecorder(..., watch_s=None);  .on_approach(t, text);  .on_command(t)
# run_scenario.py
pad_lat_lon(pad_pose, error_ne=(0.0, 0.0))                 # -> (lat_deg, lon_deg)
write_params(landing_yaml, sensor_overrides, out, landing_overrides=None)
why_invalid(run, result, ekf_ok, gusts_done, notes=())
```

New in `result.json`: `outcome` can be `no_offboard`; `final_distance_m`; `takeover` (`null`, or `t`, `nav_state`, `commands_after`); `approach` (`null`, or `t`, `h_sensor_m`, `xy_m`, `states`, `end_reason`, `refused`).

- [ ] **Step 1: Write the failing tests**

`test_test_pilot.py` (extend `Px4`: after a take-off it changes to Hold at 10 m; `'approach'` succeeds after `refuse['approach']` refusals):

```python
def test_approach_is_started_from_hold_instead_of_offboard():
    px4, pilot = Px4({'approach': 2}), PilotSequence(10.0, approach=True)
    fly(pilot, px4, 60)
    assert pilot.done and px4.nav == HOLD
    assert [c for _, c in px4.sent] == ['arm', 'takeoff', 'approach', 'approach', 'approach']
```

`test_landing_monitor.py` (synthetic flights with the existing `Flight` helper):

```python
def climb_and_approach(**kw):
    f = Flight(**kw)
    f.r.on_status(f.t, HOLD, True)
    f.h, f.xy = 10.0, (60.0, 0.0)
    f.run(0.2)
    f.r.on_approach(f.t, 'FLY_TO_PAD')
    return f.run(1.0)


def test_a_landing_after_an_approach_is_a_landing():
    f = climb_and_approach()
    f.r.on_approach(f.t, 'HANDOVER')
    f.r.on_status(f.t, OFFBOARD, True)
    f.r.on_approach(f.t, 'OFF: handed over to Offboard')
    f.state('SEARCH').land_at(0.02, 0.0).run(2.0)
    r = f.r.result()
    assert r['outcome'] == 'landed_on_pad' and r['takeover'] is None
    assert r['approach']['states'] == ['FLY_TO_PAD', 'HANDOVER', 'OFF']


def test_commands_after_a_take_over_are_counted():
    f = climb_and_approach(watch_s=5.0)
    f.r.on_command(f.t)            # before the take-over: fine
    f.r.on_status(f.t, 5, True)
    f.run(0.5)
    f.r.on_command(f.t)
    f.run(10.0)
    r = f.r.result()
    assert f.r.finished and r['outcome'] == 'no_offboard'
    assert r['takeover']['nav_state'] == 5 and r['takeover']['commands_after'] == 1


def test_an_approach_that_ends_without_offboard_ends_the_watch():
    f = climb_and_approach()
    f.r.on_approach(f.t, 'OFF: timeout')
    f.run(6.0)
    r = f.r.result()
    assert f.r.finished and r['outcome'] == 'no_offboard' and r['approach']['end_reason'] == 'timeout'
    assert r['final_distance_m'] == pytest.approx(60.0) and r['min_sensor_height_m'] == pytest.approx(10.0)


def test_only_refused_starts_are_reported_but_are_no_approach():
    f = Flight()
    f.r.on_approach(f.t, 'OFF: refused: PX4 is not in Hold')
    f.run(1.0)
    a = f.r.result()['approach']
    assert a['refused'] == ['PX4 is not in Hold'] and a['states'] == [] and f.r.result()['outcome'] == 'timeout'
```

`test_summarize.py`:

```python
def test_s7_rules():
    d = {'outcomes': ['no_offboard'], 'nav_state_end': 5, 'max_commands_after_takeover': 0}
    ok = result(outcome='no_offboard', nav_state_end=5, takeover={'t': 9.0, 'nav_state': 5, 'commands_after': 0})
    assert judge(ok, d) == []
    assert judge({**ok, 'nav_state_end': 4}, d) and judge({**ok, 'takeover': None}, d)
    assert judge({**ok, 'takeover': {**ok['takeover'], 'commands_after': 1}}, d)
    e = {'outcomes': ['no_offboard'], 'final_distance_max_m': 2.0}
    assert judge({**ok, 'final_distance_m': 1.9}, e) == [] and judge({**ok, 'final_distance_m': 2.1}, e)
```

`test_run_scenario.py`:

```python
def test_pad_lat_lon_is_what_a_gps_receiver_on_the_pad_would_show():
    # Gazebo places GPS on the WGS84 ellipsoid: at this latitude 100 m is 0.00090373 deg north, 0.00093167 deg east.
    lat0, lon0 = rs.pad_lat_lon('0 0 0.15 0 0 0')
    world = open(os.path.join(PKG, '..', 'kipa_sim', 'worlds', 'kipa_landing.sdf.in')).read()
    assert (lat0, lon0) == tuple(float(world.split(f'<{k}>')[1].split('<')[0]) for k in ('latitude_deg', 'longitude_deg'))
    lat, lon = rs.pad_lat_lon('100 0 0.15 0 0 0', (100.0, 0.0))  # Gazebo x is east
    assert lat - lat0 == pytest.approx(0.00090373, abs=1e-8) and lon - lon0 == pytest.approx(0.00093167, abs=1e-8)


def test_approach_runs_get_coordinates_and_times(tmp_path):
    s = scenario(tmp_path, approach={'pad_error_m': [[5, 0], [0, -5]], 'watch_s': 40, 'take_over_at_s': [3, 15]})
    a, b = (rs.plan_run(s, i, i)['approach'] for i in range(2))
    assert a['pad_lat_deg'] > 15.42734419 and b['pad_lon_deg'] < 73.9815321
    assert 3 <= a['take_over_at_s'] <= 15 and a['kill_node_at_s'] is None and a['watch_s'] == 40
    assert rs.plan_run(scenario(tmp_path), 0, 0)['approach'] is None


@pytest.mark.parametrize('bad, word', [
    ({'pad_eror_m': [[0, 0]]}, 'pad_eror_m'), ({'pad_error_m': [5, 0]}, 'pad_error_m'),
    ({'pad_error_m': [[0, 0]], 'take_over_at_s': 5}, 'watch_s'),
])
def test_a_mistake_in_the_approach_is_refused(tmp_path, bad, word):
    with pytest.raises(ValueError, match=word):
        scenario(tmp_path, approach=bad)


def test_which_approach_runs_count(tmp_path):
    s = scenario(tmp_path, approach={'pad_error_m': [[0, 0]], 'watch_s': 40, 'take_over_at_s': 5})
    run, started = rs.plan_run(s, 0, 0), {'states': ['FLY_TO_PAD'], 'refused': []}
    base = {**LANDED, 'outcome': 'no_offboard', 'engaged': None}

    def why_(a, notes, **kw):
        return rs.why_invalid(run, {**base, 'approach': a, **kw}, True, 0, notes)

    assert why_(started, [{'what': 'take over'}]) is None
    assert 'take over' in why_(started, [])
    assert 'never started' in why_(None, [])
    # Our node refused every start: that is our failure, so it must count, even though the pilot gave up early.
    assert why_({'states': [], 'refused': ['no good GPS position']}, [], complete=False, outcome='timeout') is None
```

Also check that `write_params(LANDING_YAML, {}, out, {'pad_lat_deg': 1.5})` changes only that value of `landing_offboard_node`.

- [ ] **Step 2: Run them; expect failures** on the missing names

Run: `cd ros2_ws/src/landing_bringup/test && python3 -m pytest -q test_test_pilot.py test_landing_monitor.py test_summarize.py test_run_scenario.py`

- [ ] **Step 3: Implement**

- `test_pilot.py`: option `--approach`. With it, the climb ends when PX4 is in Hold. A refusal is printed with its reason and tried again after `repeat_s`.
- `landing_monitor.py`: option `--watch-s`; subscriptions to `/landing/approach_state` (latched) and `/fmu/in/vehicle_command`. Approach states are printed as `EVENT` lines, too, but stay out of `timeline` and `states_visited`.
  - `takeover` is the first `nav_state` other than 4 or 14 after the approach started and before Offboard. Commands count from 0.1 s after it.
  - `min_sensor_height_m` counts from the start of the approach. Without `watch_s`, an approach that ends without Offboard is watched for 5 more seconds.
- `run_scenario.py`:
  - The times count from the first `FLY_TO_PAD`. `watch_s` is required with either of them.
  - The take-over runs `$PX4_DIR/build/px4_sitl_default/bin/px4-commander mode auto:rtl`. That does not go through ROS, so every later message on `/fmu/in/vehicle_command` comes from our node. Its note is `{'what': 'take over'}`; the kill keeps `'kill'`.
  - Record `/landing/approach_state` and `/fmu/in/vehicle_command`, too.
- `summarize.py`: a value that a new rule needs but the result lacks (no take-over, no distance) fails the run.
- Describe the new keys in the docstrings of `run_scenario.py`, `landing_monitor.py` and `summarize.py`.

- [ ] **Step 4: Run all tests of the package**

Run: `colcon build --packages-select landing_bringup --symlink-install && colcon test --packages-select landing_bringup && colcon test-result --verbose`
Expected: 0 failures.

- [ ] **Step 5: Commit** as `landing_bringup: scenarios can start with a GPS approach`

---

### Task 6: Scenarios S7a–e, one flight each

**Files:**

- Create in `ros2_ws/src/landing_bringup/config/scenarios/`: the five files below
- Test: `ros2_ws/src/landing_bringup/test/test_run_scenario.py`

**Interfaces:**

- Consumes: Task 5's scenario keys.
- Produces: the scenario names below.

All have `pad_pose: "0 0 0.15 0 0 0"`, `takeoff_alt_m: 10.0`, `runs: 5`, `timeout_s: 200`. The drone starts at `"60 0 0 0 0 0"`, except in S7a.

| File                                                                                                                       | Seed | `approach`                                               | `pass`                                                                                           |
| -------------------------------------------------------------------------------------------------------------------------- | ---- | ---------------------------------------------------------- | -------------------------------------------------------------------------------------------------- |
| `s7a_approach` (starts: `"60 0 0 0 0 0"`, `"0 60 0 0 0 1.5708"`, `"-60 0 0 0 0 3.1416"`, `"0 -60 0 0 0 4.7124"`) | 700  | `pad_error_m: [[0, 0]]`                                  | `landed_on_pad`, `touchdown_error_max_m: 0.10`                                                 |
| `s7b_approach_5m_off`                                                                                                    | 720  | `[[5, 0], [0, 5], [-5, 0], [0, -5]]`                     | the same as S7a                                                                                    |
| `s7c_approach_30m_off`                                                                                                   | 740  | `[[30, 0], [0, 30], [-30, 0], [0, -30]]`                 | `exited`, `min_sensor_height_m: 8.5`                                                           |
| `s7d_approach_take_over`                                                                                                 | 760  | `[[0, 0]]`, `watch_s: 40`, `take_over_at_s: [3, 15]` | `no_offboard`, `nav_state_end: 5`, `max_commands_after_takeover: 0`                          |
| `s7e_approach_node_kill`                                                                                                 | 780  | `[[0, 0]]`, `watch_s: 45`, `kill_node_at_s: [3, 15]` | `no_offboard`, `nav_state_end: 4`, `final_distance_max_m: 2.0`, `min_sensor_height_m: 8.5` |

- [ ] **Step 1: Write the failing test.** Add the five names to `test_all_scenarios_are_there`. Change `test_shipped_scenario_has_the_planned_number_of_runs`: 5 for the S7 scenarios, still 10 for all others. Add `test_s7_scenarios_are_set_up_as_the_plan_says`, which asserts every `approach` and `pass` value of the table, and that every S7 start is 60 m from the pad.
- [ ] **Step 2: Run it; expect it to fail** (`python3 -m pytest -q test_run_scenario.py`)
- [ ] **Step 3: Write the five files, build, run the test again;** expect it to pass
- [ ] **Step 4: Fly each scenario once** (about 10 minutes; nothing else may run)

```bash
distrobox enter px4 -- bash -c 'source ros2_ws/env.sh; for s in s7a_approach s7b_approach_5m_off s7c_approach_30m_off \
    s7d_approach_take_over s7e_approach_node_kill s1_nominal; do ros2 run landing_bringup run_scenario.py $s --runs 1 --out sim_runs/gps_try/$s; done'
```

Expected: six times `PASS: 1/1 runs passed`. Look at `launch.log` of S7a as well: one `FlyTo`, one state change to `HANDOVER`, then SEARCH.

If a flight fails, use superpowers:systematic-debugging. Do not change a limit to make it pass.

- [ ] **Step 5: Commit** as `landing_bringup: scenarios S7a-e for the GPS approach`

---

### Task 7: Batch of 55 flights and documentation

**Files:**

- Modify: `sim_runs/README.md`, `ros2_ws/README.md`, `docs/sim/sima-approach-a-worklog.md`

- [ ] **Step 1: Fly 5 runs of each scenario, new and old** (user's decision, 2026-12-23). S7a–e take about 0.7 hours, S1–S5c about 0.5 hours. Ask the user first: the computer must be left alone.

```bash
distrobox enter px4 -- bash -c 'source ros2_ws/env.sh; for s in s7a_approach s7b_approach_5m_off s7c_approach_30m_off \
    s7d_approach_take_over s7e_approach_node_kill; do ros2 run landing_bringup run_scenario.py $s --out sim_runs/gps/$s; done; \
    for s in s1_nominal s2_envelope s3_faults s4_gust s5_node_kill s5c_no_6dof; do \
    ros2 run landing_bringup run_scenario.py $s --runs 5 --out sim_runs/gps/$s; done; ros2 run landing_bringup summarize.py sim_runs/gps/*'
```

Expected: 11 scenarios `PASS`, 55 of 55 valid runs passed. S1–S5c must not be worse than the table of 2026-12-22 in `sim_runs/README.md`.

The full 10 runs of S1–S5c on the final code are still required before the first real flight (`process.md` §10). Say so in the results.

- [ ] **Step 2: Write the documentation**

- `sim_runs/README.md`: a new dated section with the result table and "What these results do not show". Include at least: S7 has only 5 runs per scenario, so a rare failure can go unseen; simulated GPS is better than real GPS; the 17 m range of 1668 is an estimate; nobody has flown the take-over with sticks or the QGC geofence.
- `ros2_ws/README.md`:
  - "GPS approach": the operator's four steps from the spec, how to watch `/landing/approach_state`, and how to stop it (change the mode, or Pause in QGC).
  - For the default sim pad, the coordinates are `15.42734419`, `73.9815321`. Set them in a copy of `landing.yaml` and pass it as `params_file:=`. Leave the values in `landing.yaml` at 0: that file must never send a real drone to an old position.
  - The five S7 rows in the scenario table.
  - The two checks by hand, written like S5b: a pad outside the geofence, and a take-over with the sticks.

- [ ] **Step 3: Check the documentation by using it:** start the three terminals as the README says, take off, call the service, and watch it land.
- [ ] **Step 4: Commit** as `docs: GPS approach results, how-to and worklog`

---

## Not in this plan

- `process.md`: §8, §10 and §12 change only after the team has decided (spec, section 8).
- The field flights, and measuring 1668's outdoor range (`process.md` §9).
- A search pattern, a moving pad, and landing without GPS.
