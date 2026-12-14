"""Foxglove bridge: connect the Foxglove app to ws://localhost:<port>.

The dev container uses host networking, so whatever address the bridge binds
to is your laptop's network. The default (127.0.0.1) keeps it local-only;
pass address:=0.0.0.0 deliberately if another machine must connect.

Meshes: the bridge serves ``package://`` URIs to the app, so launch it from a
shell where this workspace is sourced. In the app, import the layout
``go1_tools/foxglove/go1_layout.json`` (URDF from ``/go1/robot_description``).

Launch arguments:
    address:  Interface to listen on (default ``127.0.0.1``).
    port:     WebSocket port (default ``8765``).

Example::

    ros2 launch go1_tools foxglove.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Include foxglove_bridge with our defaults."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "address",
                default_value="127.0.0.1",
                description="Interface to listen on",
            ),
            DeclareLaunchArgument(
                "port", default_value="8765", description="WebSocket port"
            ),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("foxglove_bridge"),
                            "launch",
                            "foxglove_bridge_launch.xml",
                        ]
                    )
                ),
                launch_arguments={
                    "address": LaunchConfiguration("address"),
                    "port": LaunchConfiguration("port"),
                }.items(),
            ),
        ]
    )
