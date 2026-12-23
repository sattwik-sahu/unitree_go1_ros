"""Publish the Go1's own cameras under ``<namespace>/camera/<name>/<eye>/``.

Launch arguments:
    cameras:      Comma-separated: face, chin, left, right, belly; or all.
                  Default: $GO1_CAMERAS. Empty: cameras are off and this exits.
    params_file:  Camera parameters YAML (default: the node's defaults).
    namespace:    Namespace for the topics (default ``go1``).

Example::

    ros2 launch go1_cameras cameras.launch.py cameras:=face,chin
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAMERAS = ["face", "chin", "left", "right", "belly"]


def start(context):
    """Start the node, or say that cameras are off."""
    text = LaunchConfiguration("cameras").perform(context)
    names = list(dict.fromkeys(n.strip().lower() for n in text.split(",") if n.strip()))
    if not names or names == ["none"]:
        return [LogInfo(msg="Cameras are off. Turn them on with e.g. GO1_CAMERAS=face,chin")]
    if names == ["all"]:
        names = CAMERAS
    unknown = [n for n in names if n not in CAMERAS]
    if unknown:
        raise RuntimeError(
            f"Unknown camera: {', '.join(unknown)}. Choose from: {', '.join(CAMERAS)}, all"
        )
    params_file = LaunchConfiguration("params_file").perform(context)
    return [
        Node(
            package="go1_cameras",
            executable="camera_node",
            name="go1_cameras",
            namespace=LaunchConfiguration("namespace"),
            parameters=([params_file] if params_file else []) + [{"cameras": names}],
            output="screen",
        )
    ]


def generate_launch_description():
    """Build the launch description."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "cameras",
                default_value=os.environ.get("GO1_CAMERAS", ""),
                description="Comma-separated cameras: face, chin, left, right, belly; or all",
            ),
            DeclareLaunchArgument(
                "params_file", default_value="", description="Camera parameters YAML"
            ),
            DeclareLaunchArgument(
                "namespace", default_value="go1", description="Namespace for the topics"
            ),
            OpaqueFunction(function=start),
        ]
    )
