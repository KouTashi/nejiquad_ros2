"""Run NejiQuad in Gazebo Harmonic with the same controllers as the real robot."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('nejiquad_description'), 'urdf', 'nejiquad.urdf.xacro'])
    world = PathJoinSubstitution([FindPackageShare('nejiquad_gazebo'), 'worlds', 'empty.sdf'])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=true foot_mu:=', LaunchConfiguration('foot_mu')]),
        value_type=str)
    # Gazebo resolves package://nejiquad_description/meshes/... through GZ_SIM_RESOURCE_PATH.
    description_share = get_package_share_directory('nejiquad_description')

    def spawner(*args):
        return Node(package='controller_manager', executable='spawner', arguments=list(args))

    gz_launch = PathJoinSubstitution(
        [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='false: run the Gazebo server only (headless)'),
        DeclareLaunchArgument('foot_mu', default_value='0.4',
                              description='foot friction (PLA foot on wooden flooring ~0.4)'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(description_share)),
        # Server and GUI are started separately so that gui:=false runs headless.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': ['-r -s ', world]}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': '-g'}.items(),
            condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'nejiquad', '-z', '0.25']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        # One spawner for all active controllers: parallel spawners compete for the spawner lock
        # and could time out (seen in Gazebo, 2026-12-11).
        spawner('joint_state_broadcaster', 'imu_sensor_broadcaster', 'leg_controller'),
        spawner('leg_trajectory_controller', '--inactive'),
        Node(package='nejiquad_gait', executable='gait_node', output='screen',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('nejiquad_gait'), 'config', 'gait.yaml']),
                 {'use_sim_time': True}]),
    ])
