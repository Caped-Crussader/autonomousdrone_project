"""fake_kipa.launch.py — ros_gz_bridge + fake_kipa_node (plan Task 9).

Start the Gazebo world first (scripts/start_world.sh) and PX4 if you want to fly; then:

    ros2 launch kipa_sim fake_kipa.launch.py
    ros2 launch kipa_sim fake_kipa.launch.py pad_pose:="0 0 0.15 0 0 0" csv_dir:=/some/dir \
        fault_schedule:="3.0 1 0  1.0 2 0.5"

Arguments (one left empty is not passed on, so a params_file or the node's default applies):
  pad_pose        "x y z roll pitch yaw" of the pad link in the Gazebo world. Must match the
                  PAD_POSE given to start_world.sh (node default "0 0 0.15 0 0 0", as there).
  pad_moving      true: use /sim/truth/pad_odom instead of pad_pose (moving-pad world).
  csv_dir         write vendor-format CSVs (pose_6dof.csv, ...) there; empty = off.
  fault_schedule  flat triples "trigger_h_m kind duration_s ..." (kind 1 DEGRADE, 2 DROPOUT);
                  each fires once when the sensor height first drops below trigger_h_m.
  params_file     optional YAML with fake_kipa_node parameters (e.g. landing.yaml). It beats
                  the defaults here; any argument you type beats it.
  seed            sensor-noise seed (node default 1).
  use_bridge      start ros_gz_bridge here (false if another launch file runs it).
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _floats(text, what):
    parts = text.replace(',', ' ').replace('[', ' ').replace(']', ' ').split()
    try:
        return [float(p) for p in parts]
    except ValueError as e:
        raise RuntimeError(f'fake_kipa.launch.py: {what} must be numbers, got {text!r}') from e


def _typed_params_file(values):
    """Write the typed arguments to a params file under the node's exact name.

    Do not pass them as a dict: launch_ros files a dict under '/**', together with this file's
    defaults, and ROS then lets a 'fake_kipa_node:' section (landing.yaml) win over all of it.
    """
    with tempfile.NamedTemporaryFile('w', prefix='launch_params_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump({'/fake_kipa_node': {'ros__parameters': values}}, f)
    return f.name


def _setup(context):
    share = get_package_share_directory('kipa_sim')
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731

    # Defaults of this file, then params_file, then what the user typed (see _typed_params_file).
    params = [{'use_sim_time': True, 'beacons_file': os.path.join(share, 'config', 'beacons.yaml')}]
    if arg('params_file'):
        if not os.path.isfile(arg('params_file')):  # ROS would only warn, and use the built-in defaults
            raise RuntimeError(f"fake_kipa.launch.py: params_file not found: {arg('params_file')!r}")
        params.append(arg('params_file'))
    typed = {}
    if arg('pad_pose'):
        typed['pad_pose'] = _floats(arg('pad_pose'), 'pad_pose')
        if len(typed['pad_pose']) != 6:
            raise RuntimeError(f"fake_kipa.launch.py: pad_pose needs 6 numbers, got {len(typed['pad_pose'])}")
    if arg('pad_moving'):
        typed['pad_moving'] = arg('pad_moving').lower() in ('1', 'true', 'yes')
    if arg('csv_dir'):
        typed['csv_dir'] = arg('csv_dir')
    if arg('seed'):
        typed['seed'] = int(arg('seed'))
    if arg('fault_schedule'):
        typed['fault_schedule'] = _floats(arg('fault_schedule'), 'fault_schedule')
    if typed:
        params.append(_typed_params_file(typed))

    actions = [Node(package='kipa_sim', executable='fake_kipa_node', name='fake_kipa_node', output='screen',
                    parameters=params)]
    if arg('use_bridge').lower() in ('1', 'true', 'yes'):
        actions.insert(0, Node(package='ros_gz_bridge', executable='parameter_bridge', name='kipa_sim_bridge',
                               output='screen',
                               parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pad_pose', default_value=''),
        DeclareLaunchArgument('pad_moving', default_value=''),
        DeclareLaunchArgument('csv_dir', default_value=''),
        DeclareLaunchArgument('fault_schedule', default_value=''),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('seed', default_value=''),
        DeclareLaunchArgument('use_bridge', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
