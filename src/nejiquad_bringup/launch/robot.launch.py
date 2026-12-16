"""Bring up the real NejiQuad: ros2can + ros2_control + controllers + gait node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    device_id = LaunchConfiguration('device_id')
    gui = LaunchConfiguration('ros2can_gui')
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('nejiquad_description'), 'urdf', 'nejiquad.urdf.xacro'])
    controllers = PathJoinSubstitution(
        [FindPackageShare('nejiquad_bringup'), 'config', 'controllers.yaml'])
    ros2can_config = PathJoinSubstitution(
        [FindPackageShare('nejiquad_bringup'), 'config', 'ros2can.yaml'])
    # The ros2can GUI edits and saves this file. Build with --symlink-install so that
    # the share path points at the source file and the saved values survive a rebuild.
    calibration = PathJoinSubstitution(
        [FindPackageShare('nejiquad_bringup'), 'config', 'calibration.yaml'])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=false device_id:=', device_id]),
        value_type=str)

    def spawner(*args):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[*args, '--controller-manager', '/controller_manager'])

    def ros2can(condition, *args):
        return Node(package='ros2can', executable='ros2can', name='ros2can_gui',
                    output='screen', arguments=list(args),
                    parameters=[ros2can_config, {
                        'device_id': ParameterValue(device_id, value_type=int),
                        'calibration_file': calibration,
                    }],
                    condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('device_id', default_value='50',
                              description='ros2can device id of the STM32C5 board'),
        DeclareLaunchArgument('ros2can_gui', default_value='false',
                              description='true: ros2can GUI, false: --nogui console'),
        DeclareLaunchArgument('joy', default_value='false',
                              description='true: start joy_node (the ros2can GUI turns it into '
                                          'cmd_vel / body_pose)'),
        Node(package='joy', executable='joy_node', condition=IfCondition(LaunchConfiguration('joy'))),
        ros2can(IfCondition(gui)),
        ros2can(UnlessCondition(gui), '--nogui'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers], output='screen'),
        # One spawner for all active controllers: parallel spawners compete for the spawner lock
        # and could time out (seen in Gazebo, 2026-12-11).
        spawner('joint_state_broadcaster', 'imu_sensor_broadcaster', 'leg_controller'),
        spawner('leg_trajectory_controller', '--inactive'),
        Node(package='nejiquad_gait', executable='gait_node', output='screen',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('nejiquad_gait'), 'config', 'gait.yaml'])]),
    ])
