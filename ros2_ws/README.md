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

### Options

| What | How |
|---|---|
| Move the pad or the drone | `start_world.sh "" "PAD_POSE" "DRONE_POSE"`, each `"x y z roll pitch yaw"`. For the pad, z is the top of the board: keep `0.15`, so that it stands on its wheels. **Give the launch the same pad:** `sim.launch.py pad_pose:="PAD_POSE"`. |
| Inject sensor faults | `sim.launch.py fault_schedule:="3.0 1 0  1.0 2 0.5"`: a DEGRADE (1) at 3 m, then a 0.5 s DROPOUT (2) at 1 m |
| Different sensor noise | `sim.launch.py seed:=7`. Without a seed, every run repeats the same noise. |
| Save the sensor data as CSV | `sim.launch.py csv_dir:=/some/dir` |
| Change a threshold or gain | Edit `ros2_ws/src/landing_bringup/config/landing.yaml` and restart terminal 3. For a single run, use `params_file:=` with a changed copy. |
| Change how the pad looks | Edit the sizes at the top of `ros2_ws/src/kipa_sim/scripts/make_pad_model.py`, run it, and restart terminal 1. |
| Change a PX4 param | `PX4_PARAM_<NAME>=<value>` in front of `start_px4.sh`. It stops with an error if PX4 does not accept the value. |

`start_px4.sh` runs PX4 in a new folder, `sim_runs/px4/<date>/`, which git ignores. Your PX4 tree and the
params you use with a plain `make px4_sitl` stay as they are. A param you change in QGC therefore lasts
only until you stop PX4. The folder also holds `px4.log` and the flight log (`log/*/*.ulg`); old ones can
be deleted at any time.

### If something is wrong

| Symptom | Cause |
|---|---|
| Terminal 2: `no Gazebo world with x500_0 is running` | Start terminal 1 first. |
| QGC: `No suitable fusermount binary found` | That terminal is inside the distrobox. Start QGC from a host terminal. |
| QGC refuses Offboard, or drops out of it at once | Terminal 3 is not running, or its landing node has stopped. Look there for `FATAL`, for example a misspelt key in `landing.yaml`. |
| Terminal 3: the agent stops with `bind error … port: 8888` | Another `MicroXRCEAgent` is already running. PX4 uses that one, so you can carry on. |
| Terminal 3, after Ctrl-C: `[ERROR] [MicroXRCEAgent-4]: process has died … exit code -2` | Normal: that is how the agent reacts to Ctrl-C. |
| The drone sinks too fast, or bounces between RECOVER and HOMING just above the pad | Probably an overloaded computer: PX4 then misses sensor samples. In the distrobox, check the flight log with `python3 tools/sitl_headless/check_ekf_gaps.py sim_runs/px4/<date>/log/*/*.ulg`, and don't build or run other heavy jobs while the sim flies. |
| `state -> SEARCH`, then `EXIT` after 30 s | The sensor cannot see the pad. From the normal start, 7 m to the side, hover between about 5 and 15 m: higher is out of the homing beacon's range, lower is outside the field of view. |
| The drone lands beside the pad | `pad_pose` differs between terminals 1 and 3. |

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
