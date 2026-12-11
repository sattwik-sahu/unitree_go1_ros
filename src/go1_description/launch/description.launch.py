"""Publish the Go1 model: ``robot_description`` + TF for every link.

Starts ``robot_state_publisher`` in ``<namespace>``. Joint angles come from
``<namespace>/joint_states`` (published by the high-level driver, or by
joint_state_broadcaster in low-level mode).

The URDF is built from ``xacro/robot.xacro``. The ``use_mock_hardware`` and
UDP arguments only matter for low-level control: they end up in the
``<ros2_control>`` block, which robot_state_publisher ignores.

Launch arguments:
    namespace:          Namespace, must match the driver (default ``go1``).
    use_mock_hardware:  ``true`` = mock_components instead of the real robot.
    robot_ip:           Low-level UDP target IP (motion controller).
    robot_port:         Low-level UDP target port.
    local_port:         Local UDP port the robot replies to.

Example::

    ros2 launch go1_description description.launch.py namespace:=go1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Defaults mirror go1_driver/udp_config.hpp (UdpConfig::low_level_defaults)
XACRO_ARGS = {
    "use_mock_hardware": ("false", "Low-level only: simulate the robot with mock_components"),
    "robot_ip": ("192.168.123.10", "Low-level only: robot (motion controller) IP"),
    "robot_port": ("8007", "Low-level only: robot UDP port"),
    "local_port": ("8090", "Low-level only: local UDP port"),
}


def generate_launch_description():
    """Build the launch description (robot_state_publisher only)."""
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("go1_description"), "xacro", "robot.xacro"]
    )
    # xacro robot.xacro use_mock_hardware:=... robot_ip:=... ...
    command = ["xacro ", xacro_file]
    for name in XACRO_ARGS:
        command += [f" {name}:=", LaunchConfiguration(name)]
    robot_description = ParameterValue(Command(command), value_type=str)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="go1",
                description="Namespace for robot_state_publisher (must match the driver)",
            ),
            *[
                DeclareLaunchArgument(name, default_value=default, description=desc)
                for name, (default, desc) in XACRO_ARGS.items()
            ],
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                namespace=LaunchConfiguration("namespace"),
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
        ]
    )
