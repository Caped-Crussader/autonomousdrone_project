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
