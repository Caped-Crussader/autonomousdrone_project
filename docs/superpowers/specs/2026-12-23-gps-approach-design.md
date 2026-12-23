# GPS approach: fly to the pad, then hand over to Offboard

**Date:** 2026-12-23
**Status:** approved 2026-12-23. The team decisions in section 8 are still open. Built and tested in simulation, not yet on the drone: see [`sim_runs/README.md`](../../../sim_runs/README.md). `process.md` describes it since 2026-12-24, marked as not agreed yet.
**Changed after approval:** what happens when the drone stops on the way, and when PX4's data stop arriving (section 3, marked ✎). Found while writing the build plan.
**Changed after the code review of 2026-12-23** (marked ◆): Pause and "Go to location" are recognised by PX4's target, and a failsafe no longer counts as Hold.
**Applies to:** the static pad, approach A (`landing_offboard`).

## 1. What and why

Today a pilot flies the drone to within about 15 m of the pad and then switches to Offboard ([process.md](../../../process.md) §8). This design adds a stage before that, so the drone gets there by itself:

```
operator            PX4, using GPS              PX4 → our node         our node (unchanged)
take off to 10 m →  APPROACH: fly to 10 m    →  switch to Offboard  →  SEARCH → HOMING → TRACK → landed
start command       above the pad's GPS position
```

GPS only has to bring the pad's homing LED (beacon 1668) into view. From there the Kipa steers, as it does now. PX4 keeps using GPS in the background for its own velocity during the landing, also as now.

### Goals
- One start command takes the drone from a hover up to 100 m away to a landing on the pad.
- The pilot can take over at any moment, and our node never takes control back.
- If the approach is not started, the landing node behaves exactly as it does today. The pilot-flown approach stays available as the fallback.

### Not in this design
- Landing without GPS.
- A search pattern. If the pad is not in view on arrival, SEARCH hovers for 30 s and then returns to Hold, as today.
- A moving pad (open item O1 in `process.md` §16).
- Automatic arming or take-off, obstacle avoidance, routes with several waypoints.

## 2. Approaches considered

| | How | Trade-off |
|---|---|---|
| **1. Our node gives PX4 the pad's coordinates (chosen)** | PX4 flies there in its own Hold mode. On arrival, our node requests Offboard. | Little new code. PX4 does the flying, and refuses targets outside its geofence if one has been uploaded from QGC. If our node dies on the way, PX4 still flies to the pad and hovers there. |
| 2. Operator uses "Go to location" in QGroundControl (QGC) | The operator then switches to Offboard by hand. | No new code, but not autonomous. Still works as a manual fallback. |
| 3. Our node flies the whole way in Offboard | We send every setpoint. | Full control, but we would have to write and test what PX4 already does, and a node crash on the way triggers a failsafe. |

## 3. How it works

### Operator's steps
1. Measure the pad's GPS position and height (section 5) and put them in `landing.yaml`.
2. Take off to about 10 m with QGC or the RC. After a QGC take-off, PX4 is in Hold.
3. Start the approach: `ros2 service call /landing/start_approach std_srvs/srv/Trigger`
4. Watch, ready to take over with the RC mode switch or the sticks.

### Checks before starting
The service refuses, and says why, unless all of these are true:
- the drone is armed, in the air and in PX4 Hold;
- the pad's coordinates are set, and the pad is at most `approach_max_distance_m` away (this catches typing errors in the coordinates);
- PX4 has a valid global position and height that is not older than `px4_stale_s`, is not dead-reckoning, and reports a horizontal error (`eph`) of at most `approach_eph_max_m`;
- the pad's altitude is known (`padAltitude()` in `landing_controller.cpp`);
- the drone is at least `approach_min_height_m` above the pad. PX4 climbs and moves sideways at the same time, so the approach must not start near the ground.

### States

| State | What the node does | Next |
|---|---|---|
| `OFF` | Nothing. All of today's behaviour. | `FLY_TO_PAD` on an accepted start command |
| `FLY_TO_PAD` | Sends PX4 the target once, then watches the distance. | `HANDOVER` on arrival |
| `HANDOVER` | Requests Offboard every 0.5 s. | `OFF` once PX4 is in Offboard. The landing state machine then enters SEARCH by itself, as today. |

**Arrival** means: within `arrival_radius_m` sideways and `arrival_height_tol_m` in height, slower than `arrival_speed_m_s`, for `arrival_hold_s` without a break.

### When something goes wrong

| Event | Reaction |
|---|---|
| PX4 leaves Hold for any mode we did not ask for (pilot, RC loss, low battery, geofence) | `OFF`. **Send nothing.** |
| ◆ PX4 holds because of a failsafe (RC lost, battery low): it does that for `COM_FAIL_ACT_T` (5 s) before it returns | `OFF`. **Send nothing:** PX4 would take any command from us as "the pilot has taken over", and cancel the Return. |
| ◆ PX4 reports a target that is not ours (Pause or "Go to location" in QGC) | `OFF`. **Send nothing.** This also works just before the pad, where standing still looks like arriving. |
| ◆ On arrival, PX4 has never reported our target | `OFF`, staying in Hold: we would not notice a Pause here, so the node must not go on to the landing by itself. |
| GPS quality falls below the start limit | Stop the drone, then `OFF` |
| ✎ The target has no effect: the drone is not `progress_min_m` closer after `progress_timeout_s` | Send the target once more. If there is still no progress after the same time again: stop, then `OFF`. The usual cause is a target outside the geofence. |
| ✎ The drone was on its way (◆ 1 m closer, or ever faster than `arrival_speed_m_s`), but has not come closer for `progress_timeout_s` | `OFF`. **Send nothing.** An operator who presses Pause or "Go to location" in QGC leaves PX4 in Hold, so a new target or a stop from us would override them. |
| ✎ No PX4 status for `px4_stale_s` (link lost) | `OFF`. **Send nothing:** we no longer know who is flying. |
| `approach_timeout_s` is over | Stop the drone, then `OFF` |
| PX4 does not accept Offboard within `handover_timeout_s` | `OFF`. The drone keeps hovering above the pad in Hold. |
| Pad not seen after the handover | Existing behaviour: SEARCH hovers for 30 s, then PX4 Hold |
| Our node dies during the approach | PX4 finishes the flight and hovers above the pad in Hold |

After any of these, a new approach needs a new start command.

## 4. PX4 details that are easy to get wrong

Read from the PX4 v1.17 source, and confirmed in one SITL flight on 2026-12-23 (`tools/sitl_headless/check_reposition.py`):

- **Fly to a point:** 40 m in 15.2 s, top speed 3.18 m/s with a limit of 3, no height change, always in Hold.
- **Requesting Hold on the way:** still 2.93 m/s 3 s later, so it does not stop the drone. The stop command does: 0.03 m/s after 4 s.
- **Target outside the geofence:** acknowledged as accepted, and the drone stayed where it was (0.17 m).
- **Offboard from Hold:** active 0.03 s after the request.
- **PX4's status:** never more than 0.50 s between two messages.

- **Fly to the pad:** `VEHICLE_CMD_DO_REPOSITION` (192) with `param1` = speed in m/s, `param2` = 1 (required, otherwise PX4 rejects it), `param3` and `param4` = NaN, `param5`/`param6` = latitude/longitude in degrees, and `param7` = altitude above sea level.
- **Altitude:** `param7 = ref_alt − z_pad + approach_height_m`. `ref_alt` comes from `vehicle_local_position_v1`, and `z_pad` is `padAltitude()` (NED, down is positive). Homing uses the same pad altitude, so both stages agree on the height. Do not use a surveyed GPS altitude: it can be several metres off.
- **Never repeat command 192 on a timer.** Each one puts PX4 back into Hold, so a repeat would take control away from a pilot who has just taken over. Send it only while the latest status says Hold. The same goes for the Offboard request.
- **Requesting Hold does not stop an approach.** PX4 is already in Hold, so nothing changes and it flies on to the target. To stop, send command 192 with `param2` = 1 and every other parameter NaN, which PX4 treats as "pause here".
- **PX4 acknowledges command 192 even if the geofence refuses the target.** The node therefore watches the distance instead of the acknowledgement. QGC shows "Reposition is outside geofence".
- ◆ **PX4 reports where it is flying to** in `/fmu/out/position_setpoint_triplet`, on every change. It passes our latitude, longitude and altitude on unchanged, so an exact comparison tells whether the target is still ours. If the geofence refuses our target, the old one stays.
- ◆ **`nav_state` does not show a failsafe that is about to act.** It says Hold for 5 s; only `failsafe` in the same message tells. A mode request in that time cancels the failsafe, even a request for the same mode.
- ◆ **A Pause while the drone is still speeding up** makes PX4 overshoot by about 4 m and come back. That is PX4, not our node.
- **Request Offboard:** `VEHICLE_CMD_DO_SET_MODE` (176) with `param1` = 1, `param2` = 6, as `test_pilot.py` already does. The node streams setpoints all the time, so PX4 can accept it.

## 5. Measuring the pad

**Position.** Stand the drone on the pad, wait for a good GPS fix, and read latitude and longitude from QGC with at least 6 decimals (0.1 m). Using the same GPS receiver on the same day keeps the error small.

**Height.** Set `pad_below_home_m` to the body's height at rest above the take-off ground, minus the pad top's height above that same ground. If the pad top is 2 m *lower* than the take-off ground, the second number is −2 m, so an X500 gets 0.23 + 2 = 2.23 m. Measure it to within about 0.5 m. If the pad is really lower than configured, the drone stops descending too high, and the small LEDs may be out of range there.

**Approach height.** 10 m by default. With an assumed 5 m GPS error, 1668 is then about 11 m away and 27° off vertical. That is inside the sensor's 60° cone and the estimated 17 m outdoor range, and leaves room for an error of up to about 13 m.

> The 17 m range is an estimate, not a measurement. If the outdoor test (`process.md` §9) finds less than about 12 m, `approach_height_m` must come down.

## 6. Changes to the code

| Where | Change |
|---|---|
| `landing_core/approach.hpp`, `.cpp` (new) | `ApproachManager`: the start checks, states and reactions of section 3, plus the conversion of latitude/longitude to local north/east. No ROS, so it can be unit-tested. |
| `landing_offboard/landing_controller` | Owns the `ApproachManager`. `LocalPosition` gains `xy_global`, `z_global`, `ref_lat`, `ref_lon`, `ref_alt`, `eph` and `dead_reckoning`. `onVehicleStatus` also reports whether PX4 is in Hold. `TickOutput` gains an optional approach command. |
| `landing_offboard/px4_io` | Three new message builders: fly to, stop, request Offboard |
| `landing_offboard_node` | The `/landing/start_approach` service and a latched `/landing/approach_state` topic (state, plus the reason when it ends or a start is refused) |
| `landing_bringup/config/landing.yaml` | The parameters below |
| `landing_bringup/scripts` | `test_pilot.py` can start an approach instead of requesting Offboard. `run_scenario.py` works out the pad's coordinates from `pad_pose` and the world's origin, plus an optional error, and records `/landing/approach_state`. |

`LandingFsm` is not touched, and `/landing/state` keeps its current values. The approach state has its own topic so that the existing monitor and summary scripts keep working.

### Parameters (starting values)

| Name | Value | Meaning |
|---|---|---|
| `pad_lat_deg`, `pad_lon_deg` | 0.0, 0.0 | Pad position. 0, 0 means "not set", and the approach is refused. |
| `approach_height_m` | 10.0 | Height above the pad on arrival |
| `approach_speed_m_s` | 3.0 | Sideways speed limit (PX4's default is 5) |
| `approach_max_distance_m` | 100.0 | Furthest pad the node will accept |
| `approach_min_height_m` | 5.0 | Lowest height for starting |
| `approach_eph_max_m` | 3.0 | Worst accepted GPS error estimate |
| `arrival_radius_m` | 1.0 | Arrived: sideways distance to the target |
| `arrival_height_tol_m` | 1.0 | Arrived: height error |
| `arrival_speed_m_s` | 0.5 | Arrived: speed |
| `arrival_hold_s` | 1.0 | Arrived: all three must hold for this long |
| `progress_min_m`, `progress_timeout_s` | 1.0, 5.0 | "Not getting closer" check |
| `approach_timeout_s` | 90.0 | 100 m at 3 m/s takes about 35 s |
| `handover_timeout_s` | 5.0 | How long to keep requesting Offboard |
| `px4_stale_s` | 1.5 | PX4 data older than this count as missing. PX4 sends its status at least every 0.5 s. |
| `approach_auto_offboard` | true | `false`: stop after arrival and stay in Hold. For the first field flights. |

## 7. Testing

**Unit tests**
- `ApproachManager`: every start check refuses with its own reason; every row of the "goes wrong" table; no command is ever produced once PX4 has left Hold; arrival needs the full hold time.
- Coordinates: a known latitude/longitude offset gives the right metres north and east. Swapped or sign-flipped axes fail the test.
- Altitude: the pad above and below the take-off point, and after an EKF height reset.
- `px4_io`: exact parameter values, including the NaNs.
- Without a start command, `LandingController` gives the same output as before. The existing tests must pass, with no change to what they expect.

**SITL scenarios** (5 runs each: user's decision, 2026-12-23. `process.md` §10 asks for 10 per row, see section 8)

| # | Scenario | Pass |
|---|---|---|
| S7a | Start 60 m from the pad, correct coordinates | Lands within 10 cm |
| S7b | Coordinates 5 m wrong, in different directions | Lands within 10 cm |
| S7c | Coordinates 30 m wrong, so the pad is out of view | Ends in Hold and never goes below 8.5 m above the pad |
| S7d | Another mode (Return) is selected mid-approach | PX4 stays in Return, and the node sends no more commands |
| S7e | Landing node killed mid-approach | PX4 reaches the target and hovers there |

- By hand with QGC: a pad outside the geofence, and a take-over with the sticks (needs RC or a joystick).
- S1 to S5c are flown again, because the landing node has changed: 5 runs each now, and the full 10 on the final code before the first real flight.

**Field test.** One new step between steps 4 and 5 of `process.md` §12: fly the approach with `approach_auto_offboard: false`. Pass: the drone hovers above the pad, 1668 is in view, and the pilot takes over without a problem, three times in a row.

## 8. For the team to decide

1. **Is this part of the February demo?** Suggested: yes, if S7 passes and the field step works in time. Otherwise the pilot flies the approach as planned, and the demo does not depend on this.
2. **Is a command from a laptop acceptable as the start signal?** It needs a network link to the Raspberry Pi at the field. An RC switch would avoid that but needs more setup. Suggested: start with the laptop command.
3. **Changes to `process.md`** (written on 2026-12-24 as proposals, marked ⏳ there; still to be approved): §8 Engagement (add the approach stage), §10 (S7 rows, with 5 runs each as an exception to its "10 runs per row") and §12 (the new field step).

**Left to the builder:** class and function details, the log wording, and how the scenario scripts are extended.
