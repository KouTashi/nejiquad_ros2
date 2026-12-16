"""Walk NejiQuad in RViz without ros2_control or Gazebo (kinematic preview).

gait_node publishes joint_states and odom -> base_footprint itself (preview:=true), so this
only shows what the gait commands; it does not simulate balance or slipping.

  ros2 launch nejiquad_gait preview.launch.py
  ros2 run teleop_twist_keyboard teleop_twist_keyboard   # cmd_vel from the keyboard
"""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare('nejiquad_description')
    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([desc, 'urdf', 'nejiquad.urdf.xacro'])]),
        value_type=str)
    gait_config = PathJoinSubstitution([FindPackageShare('nejiquad_gait'), 'config', 'gait.yaml'])

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='nejiquad_gait', executable='gait_node', output='screen',
             parameters=[gait_config, {'preview': True}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([desc, 'rviz', 'walk.rviz'])]),
    ])
