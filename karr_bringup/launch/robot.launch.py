"""Bring up the real K.A.R.R. drive: description, ros2_control (CAN), controllers, karr_drive.

  ros2 launch karr_bringup robot.launch.py                       # everything, motors enabled once controllers start
  ros2 launch karr_bringup robot.launch.py activate:=false       # hardware configured, motors stay disabled (feedback only)
  ros2 launch karr_bringup robot.launch.py wheels:=false         # steering motors only, drive wheels disabled
  ros2 launch karr_bringup robot.launch.py can_interface:=can0
  ros2 launch karr_bringup robot.launch.py relay_board:=false   # bench without the relay board: no safety gate

Safety: karr_safety watches the relay board (via micro_ros_agent, UDP 8888 on end0) and gates karr_drive. It starts
stopped; re-arm with  ros2 service call /karr_safety/reset std_srvs/srv/Trigger

Above /cmd_vel and /joint_states this is the same graph as the simulation (karr_gazebo sim.launch.py).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def control_nodes(context, controllers):
    """ros2_control_node + spawners. activate:=false keeps both hardware components inactive (motors disabled,
    feedback still read) and loads the command controllers inactive."""
    def flag(name):
        return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')
    activate, wheels = flag('activate'), flag('wheels')
    inactive = [] if activate else ['karr_drive_hw', 'karr_steering_hw']
    if activate and not wheels:
        inactive = ['karr_drive_hw']   # steering only: wheels report feedback but stay disabled
    params = list(controllers)
    if inactive:
        params.append({'hardware_components_initial_state.inactive': inactive})
    cm = ['--controller-manager', '/controller_manager', '--controller-manager-timeout', '60']
    return [
        # ros2_control_node reads robot_description from robot_state_publisher's topic
        Node(package='controller_manager', executable='ros2_control_node', output='screen', parameters=params,
             remappings=[('~/robot_description', '/robot_description')]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', '--controller-ros-args', '-r /joint_states:=/hw/joint_states'] + cm),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['steering_controller'] + cm + ([] if activate else ['--inactive'])),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['wheel_controller'] + cm + ([] if activate and wheels else ['--inactive'])),
    ]


def generate_launch_description():
    bringup = FindPackageShare('karr_bringup')
    control = FindPackageShare('karr_control')
    can_interface = LaunchConfiguration('can_interface')

    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([bringup, 'urdf', 'karr_robot.urdf.xacro']),
                 ' can_interface:=', can_interface]),
        value_type=str)
    controllers = [PathJoinSubstitution([control, 'config', 'controllers.yaml']),
                   PathJoinSubstitution([bringup, 'config', 'controllers_robot.yaml'])]
    drive_params = [PathJoinSubstitution([control, 'config', 'drive.yaml']),
                    PathJoinSubstitution([bringup, 'config', 'drive_robot.yaml'])]
    trim = os.path.expanduser('~/.ros/karr_steering_trim.yaml')   # written by `ros2 run karr_control steering_trim.py`
    if os.path.exists(trim):
        drive_params.append(trim)
    relay_board = LaunchConfiguration('relay_board')
    safety_params = PathJoinSubstitution([FindPackageShare('karr_safety'), 'config', 'safety.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('can_interface', default_value='can_karr', description='SocketCAN interface (1 Mbit/s)'),
        DeclareLaunchArgument('activate', default_value='true',
                              description='false: load hardware + controllers but leave motors disabled'),
        DeclareLaunchArgument('wheels', default_value='true',
                              description='false: steering motors only, ODrives stay disabled (feedback only)'),
        DeclareLaunchArgument('steering_mode', default_value='front'),
        DeclareLaunchArgument('relay_board', default_value='true',
                              description='false: no micro_ros_agent and karr_safety does not require the board'),

        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}]),

        OpaqueFunction(function=control_nodes, args=[controllers]),

        # The URDF has rear steering joints with no motor this year: publish them at 0 so TF is complete.
        # Merges /hw/joint_states (from joint_state_broadcaster) into /joint_states.
        Node(package='joint_state_publisher', executable='joint_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'source_list': ['/hw/joint_states'], 'rate': 100}]),

        # karr_drive + karr_safety share one process (component container, intra-process messages).
        # karr_safety is a lifecycle node (autostart param: configures + activates itself); until active, the drive
        # stays stopped. Inspect/drive it with `ros2 lifecycle get|set /karr_safety`.
        ComposableNodeContainer(
            name='karr_core', namespace='', package='rclcpp_components', executable='component_container',
            output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='karr_safety', plugin='karr_safety::SafetySupervisor', name='karr_safety',
                    parameters=[safety_params, {'require_relay_board': relay_board, 'autostart': True}],
                    extra_arguments=[{'use_intra_process_comms': True}]),
                ComposableNode(
                    package='karr_control', plugin='karr_control::DriveNode', name='karr_drive',
                    parameters=drive_params + [{'steering_mode': LaunchConfiguration('steering_mode')}],
                    extra_arguments=[{'use_intra_process_comms': True}]),
            ]),

        # Relay board (micro-ROS over Ethernet, UDP 8888) -> /relay_board/* topics for karr_safety
        Node(package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent', output='screen',
             arguments=['udp4', '--port', '8888'], condition=IfCondition(relay_board)),
    ])
