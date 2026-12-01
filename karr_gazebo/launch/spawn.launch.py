"""Put K.A.R.R. into a running Gazebo: robot_state_publisher (sim xacro), spawn, and the ROS <-> Gazebo bridge.

One parameter_bridge process for every topic: the config is merged at launch from config/bridge_*.yaml for the enabled
sensors and written to ~/.ros/karr_bridge.yaml (one process instead of five: ~80 MB instead of ~290 MB, and one /clock
subscriber instead of five).

  ros2 launch karr_gazebo spawn.launch.py gps_mode:=single cameras:=false x:=2.0
"""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('karr_gazebo')
    cfg = lambda name: os.path.join(share, 'config', name)  # noqa: E731
    L = LaunchConfiguration
    sim_time = {'use_sim_time': True}

    def bridge(context):
        on = lambda n: L(n).perform(context).lower() in ('true', '1')  # noqa: E731
        parts = ['base', 'gps_left']
        parts += ['lidar'] if on('lidar') else []
        parts += ['cameras'] if on('cameras') else []
        parts += ['gps_right'] if L('gps_mode').perform(context) == 'dual' else []
        entries = []
        for p in parts:
            entries += yaml.safe_load(open(cfg(f'bridge_{p}.yaml'))) or []
        path = os.path.join(os.path.expanduser('~'), '.ros', 'karr_bridge.yaml')
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write(f'# written by karr_gazebo spawn.launch.py from config/bridge_{{{",".join(parts)}}}.yaml\n')
            yaml.safe_dump(entries, f, sort_keys=False)
        return [Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge', output='screen',
                     parameters=[{'config_file': path, **sim_time}])]

    return LaunchDescription([
        DeclareLaunchArgument('gps_mode', default_value='dual', description='dual (left + right antennas) | single (left)'),
        DeclareLaunchArgument('cameras', default_value='true', description='Simulate the 3 ZED cameras'),
        DeclareLaunchArgument('lidar', default_value='true', description='Simulate the Livox Mid-360 (+ IMU)'),
        DeclareLaunchArgument('name', default_value='karr', description='Gazebo model name'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.05'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('karr_description'), 'launch', 'description.launch.py')),
            launch_arguments={
                'model': os.path.join(share, 'urdf', 'karr_sim.urdf.xacro'),
                'xacro_args': ['gps_mode:=', L('gps_mode'), ' cameras:=', L('cameras'), ' lidar:=', L('lidar')],
                'use_sim_time': 'true',
            }.items()),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', L('name'),
                        '-x', L('x'), '-y', L('y'), '-z', L('z'), '-Y', L('yaw')]),

        OpaqueFunction(function=bridge),
    ])
