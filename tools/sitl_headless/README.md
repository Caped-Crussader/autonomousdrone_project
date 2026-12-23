# sitl_headless — scripted SITL sessions without QGC

These are the reference tools Claude used on branch `sima` (plan Tasks 9–11). They exist
because a headless session cannot click in QGC or type at `pxh>`. They are **not** the
pipeline: to run the sim, use `start_px4.sh` and `sim.launch.py` (plan Task 11, see
[`ros2_ws/README.md`](../../ros2_ws/README.md#run-the-landing-sim)). The scenario runner is Task 12.

| File | What it does |
|---|---|
| `session.sh` | Starts the world, PX4, the XRCE agent, `fake_kipa.launch.py` and a bag recording, then runs a pilot. On exit it stops everything, by process group. |
| `check_step2.py` | Runs the plan Task 9 Step 2 checks (rate, height, signs, altitude sweep) on a `session.sh` run of `fly_pattern.py --pattern step2`. |
| `pilot_offboard_landing.sh` | The QGC stand-in for plan Task 10 Step 3. It runs `commander takeoff`, then `commander mode offboard`, then waits for the disarm. With `--leave-offboard-at STATE` it instead switches PX4 out of Offboard (Position mode first, then Hold). With `--carry-and-rearm` it moves the landed drone elsewhere and arms it again while still in Offboard: it must stay within 0.15 m (`REARM_MAX_M`). |
| `check_landing.py` | Reads the bag of a landing run: the `/landing/state` timeline, the touchdown error against ground truth, how far the drone moves if it is armed again, and the estimate's error by height. |
| `check_reposition.py` | A pilot for `session.sh`: flies each PX4 behaviour that the GPS approach relies on once (fly to a GPS point in Hold, pause, geofence, Offboard from Hold). Our landing node is not involved. |
| `check_approach_override.py` | A pilot for `session.sh`, with the landing node: does the node keep out of the way when somebody presses Pause during a GPS approach, or when a failsafe is about to return? PX4 stays in Hold in both cases, so the scenarios S7a–e cannot show it. |
| `check_ekf_gaps.py` | Tells from a PX4 flight log whether the computer kept up. If not, PX4 missed sensor samples, and the flight says nothing about the controller. |
| `test_session.sh` | Checks that `session.sh` refuses run names that could make it delete anything but its own run folder. Takes a second and starts nothing. |

Run them inside the `px4` distrobox, after building `ros2_ws`:

```bash
# Task 9 Step 2: hover over the pad, 1 m north, 1 m east, altitude sweep to 7 m
distrobox enter px4 -- env HZ_AFTER=hover_1m tools/sitl_headless/session.sh step2 \
    "0 0 0.17 0 0 0" "0 0 0.15 0 0 0" -- --pattern step2
distrobox enter px4 -- bash -c 'source ros2_ws/env.sh && python3 tools/sitl_headless/check_step2.py sim_runs/headless/step2'

# Task 9 Step 4: fidelity flight with CSV export, then the real-log analysis on the CSVs
distrobox enter px4 -- tools/sitl_headless/session.sh fidelity "0 0 0.17 0 0 0" "0 0 0.15 0 0 0" \
    csv_dir:=$PWD/sim_runs/headless/fidelity/fake_csv -- --pattern fidelity
CSV_ONLY=1 OUT=sim_runs/headless/fidelity/an tools/falcon_log_analysis/run_all.sh none sim_runs/headless/fidelity/fake_csv
```

```bash
# Task 10 Step 3: closed-loop landing from 10 m, then the "leave Offboard mid-descent" check
# session.sh starts the simulated sensor itself, so only the landing node is added here
L="ros2 run landing_offboard landing_offboard_node --ros-args --params-file $PWD/ros2_ws/src/landing_bringup/config/landing.yaml -p use_sim_time:=true"
distrobox enter px4 -- env PX4_EXTRA_ENV=PX4_PARAM_MIS_TAKEOFF_ALT=10 "EXTRA_CMD=$L" \
    PILOT_CMD=$PWD/tools/sitl_headless/pilot_offboard_landing.sh \
    "BAG_TOPICS=/sim/truth/drone_odom /fmu/out/vehicle_status_v1 /fmu/out/vehicle_land_detected /landing/state /landing/pad_rel" \
    tools/sitl_headless/session.sh t10_land "6 4 0 0 0 0" "0 0 0.15 0 0 0"
distrobox enter px4 -- bash -c 'source ros2_ws/env.sh && python3 tools/sitl_headless/check_landing.py sim_runs/headless/t10_land'
# same, with PILOT_CMD="$PWD/tools/sitl_headless/pilot_offboard_landing.sh --leave-offboard-at TRACK"
```

```bash
# GPS approach plan, Task 1: does PX4 behave as the design assumes? Results in pilot.log
distrobox enter px4 -- env "PX4_EXTRA_ENV=PX4_PARAM_MIS_TAKEOFF_ALT=10 PX4_PARAM_GF_MAX_HOR_DIST=80" \
    PILOT_CMD="python3 $PWD/tools/sitl_headless/check_reposition.py" \
    tools/sitl_headless/session.sh reposition "0 0 0 0 0 0" "20 -20 0.15 0 0 0"
```

```bash
# GPS approach: Pause and failsafe on the way. Results in pilot.log. First make a copy of landing.yaml with the
# pad's position, sim_runs/landing_gps.yaml: see "GPS approach" in ros2_ws/README.md
L="ros2 run landing_offboard landing_offboard_node --ros-args --params-file $PWD/sim_runs/landing_gps.yaml -p use_sim_time:=true"
distrobox enter px4 -- env PX4_EXTRA_ENV=PX4_PARAM_MIS_TAKEOFF_ALT=10 "EXTRA_CMD=$L" \
    PILOT_CMD="python3 $PWD/tools/sitl_headless/check_approach_override.py" \
    tools/sitl_headless/session.sh override "0 -25 0 0 0 1.5708" "0 0 0.15 0 0 0"
```

The arguments are: run name, `DRONE_POSE` and `PAD_POSE` (both as for `start_world.sh`), then
`fake_kipa.launch.py` arguments, then `--` and the `fly_pattern.py` arguments. The pilot can be
replaced, and the session tuned, through environment variables:

| Variable | Effect |
|---|---|
| `PILOT_CMD` | A shell command run in the foreground instead of `fly_pattern.py`. |
| `EXTRA_CMD` | A background command, for example a node under test. |
| `HOLD_S` | With no pilot at all, how many seconds to wait. |
| `BAG_TOPICS` | The topics to record. |
| `PX4_EXTRA_ENV` | More `PX4_PARAM_*` assignments for PX4. |
| `PX4_SHOW_PARAMS` | More params to print into `params.log`. |

Things it does that are easy to get wrong by hand:

- **PX4 gets a private working directory:** `px4 -d -w sim_runs/headless/<name>/px4`.
  Runtime `param set` is autosaved into PX4's `parameters.bson`. With the default rootfs that
  file lives in `~/Code/PX4-Autopilot/build/...` and would change your later runs. Here it stays
  in the run directory, and the PX4 tree is never written.
- **`NAV_DLL_ACT 0` is set after boot**, with `px4-param`, because the environment variable
  cannot set a firmware default.
- **SIGINT is restored for background jobs** (`env --default-signal=INT`). A non-interactive
  shell starts background jobs with SIGINT ignored. Without the restore, `ros2 bag` is killed
  and leaves a bag with no `metadata.yaml`, which `ros2 bag reindex` can repair.
- **The output folder is `sim_runs/headless/<name>/`**, which git ignores. It holds `*.log`,
  `params.log`, `gz_topics.txt`, `bag/` and `px4/`.
