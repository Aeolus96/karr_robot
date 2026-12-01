"""Start the ros2_control controllers and the karr_drive node. Needs a running controller_manager
(Gazebo's gz_ros2_control, or the real robot's ros2_control_node).

  ros2 launch karr_control control.launch.py use_sim_time:=true steering_mode:=four_wheel
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    cm = LaunchConfiguration('controller_manager')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use /clock (simulation)'),
        DeclareLaunchArgument('steering_mode', default_value='front',
                              description='front (rear locked) | four_wheel (4WS / double Ackermann)'),
        DeclareLaunchArgument('drive_params',
                              default_value=PathJoinSubstitution([FindPackageShare('karr_control'), 'config', 'drive.yaml']),
                              description='karr_drive parameter file'),
        DeclareLaunchArgument('controller_manager', default_value='/controller_manager'),

        # One spawner for all three. --switch-timeout: activation waits for controller_manager update cycles, which
        # take longer than the 5 s default when the sim runs slowly (software rendering, big worlds).
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'steering_controller', 'wheel_controller',
                        '--controller-manager', cm, '--controller-manager-timeout', '120', '--switch-timeout', '60'],
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='karr_control', executable='drive_node', name='karr_drive', output='screen',
             parameters=[LaunchConfiguration('drive_params'),
                         {'use_sim_time': use_sim_time, 'steering_mode': LaunchConfiguration('steering_mode')}]),
    ])
