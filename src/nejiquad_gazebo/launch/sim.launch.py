"""Run NejiQuad in Gazebo Harmonic with the same controllers as the real robot."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('nejiquad_description'), 'urdf', 'nejiquad.urdf.xacro'])
    world = PathJoinSubstitution([FindPackageShare('nejiquad_gazebo'), 'worlds', 'empty.sdf'])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=true']), value_type=str)

    def spawner(name, *extra):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, *extra])

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': ['-r ', world]}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'nejiquad', '-z', '0.25']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        spawner('joint_state_broadcaster'),
        spawner('imu_sensor_broadcaster'),
        spawner('leg_controller'),
        spawner('leg_trajectory_controller', '--inactive'),
        Node(package='nejiquad_gait', executable='gait_node', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
