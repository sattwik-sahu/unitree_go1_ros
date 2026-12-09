"""Publish the Go1 model: robot_description + TF for every link.

Joint angles come from `joint_states` in the same namespace (the go1_driver
publishes them as <namespace>/joint_states).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('go1_description'), 'xacro', 'robot.xacro'])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='go1',
            description='Namespace for robot_state_publisher (must match the driver)',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
    ])
