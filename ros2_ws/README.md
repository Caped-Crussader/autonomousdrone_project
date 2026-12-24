# ros2_ws — simulation workspace

ROS 2 Jazzy colcon workspace for the Kipa precision-landing simulation.
The task-by-task build guide is
[`docs/superpowers/plans/2026-12-05-simulation-pipeline.md`](../docs/superpowers/plans/2026-12-05-simulation-pipeline.md);
the design it implements is [`process.md`](../process.md).

Everything here runs **inside the `px4` distrobox** (`distrobox enter px4`), in bash or zsh.

## Environment

```bash
source ros2_ws/env.sh
```

This sources ROS 2 Jazzy, the `px4_msgs` underlay (`~/Code/ws_px4`), PX4's Gazebo
variables (`~/Code/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh`) and this
workspace's `install/setup.bash` if it exists. It also appends
`ros2_ws/src/kipa_sim/models` to `GZ_SIM_RESOURCE_PATH`.
Override the locations with `PX4_DIR=...` / `WS_PX4=...` before sourcing.
It picks `setup.bash` or `setup.zsh` to match your shell, and refuses other shells
(a POSIX `sh` cannot tell a sourced file its own path). Check it with
`bash ros2_ws/tests/test_env.sh`.
Re-source it after every build so new packages are found.

## Build

```bash
cd ros2_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

If you switch an existing build between `--symlink-install` and a plain `colcon build`,
delete `build/` and `install/` first. Otherwise `falcon_interfaces` fails with
"failed to create symbolic link … existing path cannot be removed: Is a directory".

## Run the landing sim

First build the workspace (above). Then open three terminals **in the `px4` distrobox** and one on
the host. Start them in this order, from the repo root:

```bash
# Terminal 1: Gazebo, with our world (pad + x500). Leave out --gui to run without a window.
distrobox enter px4
ros2_ws/src/kipa_sim/scripts/start_world.sh --gui
# OR (for the ground image)
ros2_ws/src/kipa_sim/scripts/start_world.sh ros2_ws/src/kipa_sim/worlds/gec_goa.sdf.in --gui

# Terminal 2: PX4, attached to that x500. Wait for "PX4 is ready".
distrobox enter px4
ros2_ws/src/landing_bringup/scripts/start_px4.sh

# Terminal 3: everything ROS: bridge, simulated Kipa, landing node, and the XRCE agent (PX4 <-> ROS 2)
distrobox enter px4
source ros2_ws/env.sh
ros2 launch landing_bringup sim.launch.py
```

Then start QGroundControl in a **new terminal on the host**, without `distrobox enter`. It finds PX4 by
itself (UDP 14550):

```bash
~/Downloads/QGroundControl-x86_64.AppImage
```

QGC hides Offboard mode by default. Show it once: click the flight mode in the top toolbar, expand the
panel with the arrow at its side, switch on **Edit Displayed Flight Modes**, tick **Offboard**, and
switch editing off again.

Then, in QGC:

1. **Take off to 10 m** and wait until the drone hovers. PX4's default is 2.5 m, which is too low: the pad
   is then out of the sensor's view.
2. **Change the flight mode to Offboard:** click the flight mode, then click **and hold** Offboard. The
   landing node now flies. (Not "Precision Landing": that is PX4's own mode, which does not use our node.)

Terminal 3 shows the progress as `state -> …`: SEARCH, HOMING, TRACK, COMMIT, TOUCHDOWN, then IDLE
once PX4 has disarmed. From 10 m this takes about half a minute. To take back control, switch QGC to
**Hold**. (PX4 refuses Position mode without RC or QGC's virtual joystick.)

To stop, press Ctrl-C in terminal 3, then 2, then 1. Restart all three for a new run.

Without QGC, a fourth distrobox terminal can fly it. PX4's default take-off height is 2.5 m, so start
terminal 2 with `PX4_PARAM_MIS_TAKEOFF_ALT=10` in front of `start_px4.sh`, then:

```bash
B=~/Code/PX4-Autopilot/build/px4_sitl_default/bin
$B/px4-commander takeoff          # wait until it hovers
$B/px4-commander mode offboard
```

### GPS approach

One command brings the drone from up to 100 m away to a landing on the pad. PX4 flies it to 10 m above the
pad's GPS position in Hold. There the landing node switches to Offboard by itself and lands as usual.
Why it works this way: [design](../docs/superpowers/specs/2026-12-23-gps-approach-design.md).

The steps below are for the **sim**. For the real drone, read [the note at the end](#on-the-real-drone) first.

1. **Tell the node where the pad is.** The sim's default pad is at `15.42734419`, `73.9815321`. Put the
   position in a **copy** of `landing.yaml`, from the repo root:

   ```bash
   sed -e 's/pad_lat_deg: 0.0/pad_lat_deg: 15.42734419/' -e 's/pad_lon_deg: 0.0/pad_lon_deg: 73.9815321/' \
       ros2_ws/src/landing_bringup/config/landing.yaml > sim_runs/landing_gps.yaml
   ```

   Leave the values in `landing.yaml` itself at 0. That means "not set", and every start is refused: this
   file must never send a real drone to an old position.
2. **Start the three terminals** as above, with the drone 60 m from the pad and your copy of the parameters:

   ```bash
   ros2_ws/src/kipa_sim/scripts/start_world.sh "" "" "60 0 0 0 0 0" --gui                        # terminal 1
   PX4_PARAM_MIS_TAKEOFF_ALT=10 ros2_ws/src/landing_bringup/scripts/start_px4.sh                 # terminal 2
   ros2 launch landing_bringup sim.launch.py params_file:=$PWD/sim_runs/landing_gps.yaml         # terminal 3
   ```

   Then **take off to 10 m** with QGC (or `px4-commander takeoff`, see above), and wait until the drone hovers.
3. **Start the approach** from a fourth distrobox terminal, after `source ros2_ws/env.sh`:

   ```bash
   ros2 service call /landing/start_approach std_srvs/srv/Trigger
   ```
4. **Watch, ready to take over.** `ros2 topic echo /landing/approach_state` shows how it goes, and so does
   terminal 3 (`approach -> …`):

| `/landing/approach_state`             | Meaning                                                                                                        |
| --------------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `OFF`                                 | No approach has been started yet.                                                                              |
| `OFF: refused: …`                    | It did not start, and says why. The answer to the service call says the same.                                  |
| `FLY_TO_PAD`                          | PX4 is flying to the pad.                                                                                      |
| `HANDOVER`                            | Above the pad. The node asks PX4 for Offboard.                                                                 |
| `OFF: handed over to Offboard`        | **The drone is now landing.** From here on, follow `/landing/state`, or `state -> …` in terminal 3. |
| `OFF: PX4 did not confirm our target` | A message from PX4 got lost. The drone hovers above the pad in Hold. Call the service again.                   |
| `OFF: …` with any other reason       | The approach has ended before the landing. The node sends nothing more.                                        |

**To stop it on the way to the pad:**

| Do this                                                        | The drone                                                         |
| -------------------------------------------------------------- | ----------------------------------------------------------------- |
| Change to **Position** (needs an RC or virtual joystick) | You fly it.                                                       |
| Press **Pause** in QGC                                   | Stops, stays in Hold and does not land.                           |
| Change to **Return**                                     | Climbs to 30 m if it is not close to home, flies home, and lands. |

**Stop it early:** the drone flies up to 4 m further before it stops or turns back. Selecting **Hold** does not
stop it on the way, because PX4 is already in Hold then. Once it is landing (in Offboard), Hold does stop it.

If the pad is not in view on arrival, the drone hovers for 30 s and then stays in Hold. After any stop, call the
service again for a new approach.

#### On the real drone

**Not yet.** `process.md` §10 first asks for 10 passed runs each of S1–S5c on the final code. After that, make a copy
of `landing.yaml` for the field. The values in it are for the sim, so change at least these:

| Parameter                        | Value for the field                                                                                               |
| -------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| `pad_lat_deg`, `pad_lon_deg` | Measured on the same day, see the [design](../docs/superpowers/specs/2026-12-23-gps-approach-design.md), section 5 |
| `pad_below_home_m`             | Measured, same section. If it is wrong, the drone flies too low or too high above the pad.                        |
| `pad_altitude_from_home`       | `true`                                                                                                          |
| `mount_t_BS`                   | Measured on the drone                                                                                             |
| `approach_auto_offboard`       | `false` for the first flights: the drone then stays in Hold above the pad instead of landing                    |

### Options

| What                                          | How                                                                                                                                                                                                                                                                                                                                     |
| --------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| See the GEC Goa field instead of a grey floor | Once per computer: `python3 ros2_ws/src/kipa_sim/scripts/make_ground_photo.py`. It builds the ground photo from the map tiles QGC has saved, and says so if some are missing. Then use this in terminal 1: `ros2_ws/src/kipa_sim/scripts/start_world.sh ros2_ws/src/kipa_sim/worlds/gec_goa.sdf.in --gui`. The rest stays the same. |
| Move the pad or the drone                     | `start_world.sh "" "PAD_POSE" "DRONE_POSE"`, each `"x y z roll pitch yaw"`. For the pad, z is the top of the board: keep `0.15`, so that it stands on its wheels. **Give the launch the same pad:** `sim.launch.py pad_pose:="PAD_POSE"`.                                                                                 |
| Inject sensor faults                          | `sim.launch.py fault_schedule:="3.0 1 0  1.0 2 0.5"`: a DEGRADE (1) at 3 m, then a 0.5 s DROPOUT (2) at 1 m                                                                                                                                                                                                                           |
| Different sensor noise                        | `sim.launch.py seed:=7`. Without a seed, every run repeats the same noise.                                                                                                                                                                                                                                                            |
| Save the sensor data as CSV                   | `sim.launch.py csv_dir:=/some/dir`                                                                                                                                                                                                                                                                                                    |
| Change a threshold or gain                    | Edit `ros2_ws/src/landing_bringup/config/landing.yaml` and restart terminal 3. For a single run, use `params_file:=` with a changed copy.                                                                                                                                                                                           |
| Change how the pad looks                      | Edit the sizes at the top of `ros2_ws/src/kipa_sim/scripts/make_pad_model.py`, run it, and restart terminal 1.                                                                                                                                                                                                                        |
| Change a PX4 param                            | `PX4_PARAM_<NAME>=<value>` in front of `start_px4.sh`. It stops with an error if PX4 does not accept the value.                                                                                                                                                                                                                     |

`start_px4.sh` runs PX4 in a new folder, `sim_runs/px4/<date>/`, which git ignores. Your PX4 tree and the
params you use with a plain `make px4_sitl` stay as they are. A param you change in QGC therefore lasts
only until you stop PX4. The folder also holds `px4.log` and the flight log (`log/*/*.ulg`); old ones can
be deleted at any time.

### If something is wrong

| Symptom                                                                                    | Cause                                                                                                                                                                                                                                                        |
| ------------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Terminal 2: `no Gazebo world with x500_0 is running`                                     | Start terminal 1 first.                                                                                                                                                                                                                                      |
| QGC: `No suitable fusermount binary found`                                               | That terminal is inside the distrobox. Start QGC from a host terminal.                                                                                                                                                                                       |
| QGC refuses Offboard, or drops out of it at once                                           | Terminal 3 is not running, or its landing node has stopped. Look there for `FATAL`, for example a misspelt key in `landing.yaml`.                                                                                                                        |
| Terminal 3: the agent stops with `bind error … port: 8888`                              | Another `MicroXRCEAgent` is already running. PX4 uses that one, so you can carry on.                                                                                                                                                                       |
| Terminal 3, after Ctrl-C: `[ERROR] [MicroXRCEAgent-4]: process has died … exit code -2` | Normal: that is how the agent reacts to Ctrl-C.                                                                                                                                                                                                              |
| The drone sinks too fast, or bounces between RECOVER and HOMING just above the pad         | Probably an overloaded computer: PX4 then misses sensor samples. In the distrobox, check the flight log with `python3 tools/sitl_headless/check_ekf_gaps.py sim_runs/px4/<date>/log/*/*.ulg`, and don't build or run other heavy jobs while the sim flies. |
| `state -> SEARCH`, then `EXIT` after 30 s                                              | The sensor cannot see the pad. From the normal start, 7 m to the side, hover between about 5 and 15 m: higher is out of the homing beacon's range, lower is outside the field of view.                                                                       |
| The drone lands beside the pad                                                             | `pad_pose` differs between terminals 1 and 3.                                                                                                                                                                                                              |
| `state -> COMMIT`, then `state -> RECOVER`, and it climbs again                        | Something pushed it more than 10 cm off the pad centre in the final descent, so it tries again (`commit_abort_exy_m` in `landing.yaml`).                                                                                                                 |

## Automatic landing scenarios

`run_scenario.py` flies a scenario many times without anyone watching, and says whether it passed. The
latest results are in [`sim_runs/README.md`](../sim_runs/README.md). S1–S5c have 10 runs each, the GPS scenarios
S7a–e have 5.

```bash
distrobox enter px4
source ros2_ws/env.sh
ros2 run landing_bringup run_scenario.py s1_nominal --runs 1 --out sim_runs/try1    # one landing, about 1 minute
ros2 run landing_bringup run_scenario.py s1_nominal                                 # all 10, about 10 minutes
ros2 run landing_bringup summarize.py sim_runs/s1_nominal                           # show the verdict again
```

It starts and stops everything itself (Gazebo, PX4, the launch file, the recording), so close your own sim
first. Leave the computer alone while it flies: a run in which PX4 missed sensor samples does not count and
is flown again.

| Scenario                   | What happens                                                | Passes if                                                                      |
| -------------------------- | ----------------------------------------------------------- | ------------------------------------------------------------------------------ |
| `s1_nominal`             | Normal landing, four headings                               | On the pad, less than 10 cm from the centre                                    |
| `s2_envelope`            | Starts 12 m up and 9 m to the side                          | On the pad                                                                     |
| `s3_faults`              | The sensor fails at 3.0, 1.0 and 0.4 m                      | Stops descending at once; lands on the pad or gives up cleanly                 |
| `s4_gust`                | 8 N sideways for 2 s in TRACK, and again when COMMIT starts | On the pad                                                                     |
| `s5_node_kill`           | The landing node is killed at a random moment               | PX4 is in Hold within 1 s, no crash                                            |
| `s5c_no_6dof`            | 6DOF never locks                                            | Gives up, and never goes below 4.7 m                                           |
| `s7a_approach`           | GPS approach from 60 m away, from four sides                | On the pad, less than 10 cm from the centre                                    |
| `s7b_approach_5m_off`    | The same, with the pad's coordinates 5 m wrong              | On the pad, less than 10 cm from the centre                                    |
| `s7c_approach_30m_off`   | Coordinates 30 m wrong: the pad is out of view              | Gives up, ends in Hold, and never goes below 8.5 m                             |
| `s7d_approach_take_over` | Return is selected on the way                               | PX4 stays in Return, and the node sends nothing more                           |
| `s7e_approach_node_kill` | The landing node is killed on the way                       | PX4 flies on and hovers less than 2 m from the pad's centre, never below 8.5 m |

- **Results:** `sim_runs/<scenario>/run_NN/` holds `result.json` (what happened), `run.json` (what was
  planned), a rosbag, the PX4 flight log and all program logs. Git ignores them. Nothing is overwritten:
  delete the folder or give another `--out`.
- **Scenarios** are the YAML files in `src/landing_bringup/config/scenarios/`. The start of
  `run_scenario.py` explains every key, the start of `summarize.py` every pass rule.
- **"On the pad"** means less than 18 cm from the centre, so that the skids are fully on the board.

### S5b: RC loss and pilot override (by hand)

Needs QGroundControl and your hands on the sticks. Do each part in a new flight. Nobody has done this
test yet; please note the result in `sim_runs/README.md`.

1. Start the three terminals as above, but terminal 2 with RC loss switched on:

   ```bash
   PX4_PARAM_COM_RCL_EXCEPT=0 ros2_ws/src/landing_bringup/scripts/start_px4.sh
   ```
2. In QGC, switch on the **virtual joystick** (Application Settings → Fly View; in older
   versions → General). Two sticks appear in the Fly view.
3. Take off to 10 m, change to Offboard, and wait for `state -> TRACK` in terminal 3. Then:

| Part           | Do this in TRACK                                                | Expected                                                                          |
| -------------- | --------------------------------------------------------------- | --------------------------------------------------------------------------------- |
| RC loss        | Switch the virtual joystick off                                 | Terminal 3: `state -> IDLE`. PX4 holds for 5 s, then changes to Return.         |
| Stick override | Push a stick far to one side                                    | PX4 changes to Position mode at once, and you fly. Terminal 3: `state -> IDLE`. |
| Mode switch    | Change to Position, move away a little, change back to Offboard | `state -> IDLE`, then `state -> SEARCH`, and it lands on the pad.             |

### GPS approach: geofence, Pause and take-over with the sticks (by hand)

Needs QGroundControl, and for part 3 your hands on the sticks. Nobody has done these checks yet; please
note the result in `sim_runs/README.md`. Do each part in a new flight, set up as in
[GPS approach](#gps-approach), but don't call the service yet.

1. **A pad outside the geofence.** Before the take-off, open QGC's Plan view, add a **circular fence** of
   about 30 m radius around the drone, and upload it. The pad, 60 m away, is now outside.
2. **Pause.** Scripts have tested it with the same command, but nobody has pressed the button.
3. **Take-over with the sticks.** Before the take-off, switch on QGC's **virtual joystick**, as for S5b.

| Part     | Do this                                                                 | Expected                                                                                                                                                                                                |
| -------- | ----------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Geofence | Take off, hover, call the service                                       | The drone does not move. QGC: "Reposition is outside geofence". Terminal 3: `FlyTo`, again after 5 s, then `Stop` and `approach -> OFF: PX4 does not fly to the pad: is it outside the geofence?` |
| Pause    | Take off, call the service, and press Pause in QGC on the way           | The drone stops after up to 4 m and stays in Hold. Terminal 3: `approach -> OFF: PX4 was given another target`, and no more commands.                                                                 |
| Sticks   | Take off, call the service, and push a stick far to one side on the way | PX4 changes to Position mode at once, and you fly. Terminal 3: `approach -> OFF: PX4 is not in Hold any more, or in a failsafe`, and no more commands.                                                |

## Test

```bash
colcon test --event-handlers console_direct+ && colcon test-result --verbose
```

`colcon test` itself exits 0 even when a test fails; `colcon test-result` is what
reports (and returns non-zero for) failures. One package / one binary / one case:

```bash
colcon test --packages-select landing_core && colcon test-result --verbose
colcon test --packages-select landing_core --ctest-args -R test_gate
./build/landing_core/test_gate --gtest_filter='Gate.DriftReinit'
```

`build/`, `install/` and `log/` are git-ignored.
