"""sim.launch.py — the ROS side of the landing sim, in one command (plan Task 11).

Start the Gazebo world (kipa_sim/scripts/start_world.sh) and PX4 (scripts/start_px4.sh) first:

    ros2 launch landing_bringup sim.launch.py
    ros2 launch landing_bringup sim.launch.py fault_schedule:="3.0 1 0  1.0 2 0.5" seed:=7

It starts ros_gz_bridge and fake_kipa_node (through kipa_sim's fake_kipa.launch.py),
landing_offboard_node, and MicroXRCEAgent, which connects PX4 to ROS 2. All nodes use sim time.

Arguments (one left empty is not passed on, so params_file or the node's default applies):
  pad_pose        "x y z roll pitch yaw" of the pad. Must match the PAD_POSE of start_world.sh.
  pad_moving      true: take the pad pose from /sim/truth/pad_odom (moving-pad world).
  csv_dir         write the simulated sensor's data there as vendor-format CSVs.
  fault_schedule  flat triples "trigger_h_m kind duration_s ..." (kind 1 DEGRADE, 2 DROPOUT).
  seed            sensor-noise seed. Without it every run repeats the same noise.
  params_file     parameters of both nodes; default: this package's config/landing.yaml. Give a
                  full copy of that file: what is missing falls back to the built-in defaults.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

FAKE_KIPA_ARGS = ('pad_pose', 'pad_moving', 'csv_dir', 'fault_schedule', 'seed')


def generate_launch_description():
    landing_yaml = os.path.join(get_package_share_directory('landing_bringup'), 'config', 'landing.yaml')
    fake_kipa = os.path.join(get_package_share_directory('kipa_sim'), 'launch', 'fake_kipa.launch.py')
    params_file = LaunchConfiguration('params_file')
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value='') for name in FAKE_KIPA_ARGS],
        DeclareLaunchArgument('params_file', default_value=landing_yaml),
        SetParameter('use_sim_time', True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(fake_kipa),
            launch_arguments=[('params_file', params_file),
                              *[(name, LaunchConfiguration(name)) for name in FAKE_KIPA_ARGS]]),
        Node(package='landing_offboard', executable='landing_offboard_node', name='landing_offboard_node',
             output='screen', parameters=[params_file]),
        # Last: if an argument above is refused, launch aborts and would leave the agent running.
        # If the port is taken, an agent is already running. That one serves PX4 just as well.
        ExecuteProcess(cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'], output='screen'),
    ])
