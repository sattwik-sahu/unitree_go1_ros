"""Go1 HIGH-level (sport mode) control.

Starts, in ``<namespace>``:
  * robot_state_publisher (3D model, TF for every link)
  * go1_high_level driver: ``cmd_vel`` in; ``odom``, ``imu``, ``joint_states``,
    ``battery`` and TF ``odom -> base_link`` out

Robot IP/ports, speed limits and frames come from ``params_file``
(``config/params.high.yaml``).

Launch arguments:
    params_file:  High-level parameters YAML (required).
    namespace:    Namespace for nodes and topics (default ``go1``).
    use_mock_hardware: ``true`` = no robot: a stand-in driver integrates ``cmd_vel``.
    robot_ip:     Overrides ``robot_ip`` from params_file (default: keep it).

Example::

    ros2 launch go1_bringup go1_high.launch.py \\
        params_file:=/ros2_ws/config/params.high.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Build the launch description."""
    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("params_file")

    # robot_description + TF for every link, driven by <namespace>/joint_states
    robot_model = IncludeLaunchDescription(
        PathJoinSubstitution(
            [FindPackageShare("go1_description"), "launch", "description.launch.py"]
        ),
        launch_arguments={"namespace": namespace}.items(),
    )

    use_mock_hardware = LaunchConfiguration("use_mock_hardware")

    def driver(context):
        """The real driver; ``robot_ip``, when given, overrides params_file."""
        robot_ip = LaunchConfiguration("robot_ip").perform(context)
        overrides = [{"robot_ip": robot_ip}] if robot_ip else []
        return [
            Node(
                package="go1_driver",
                executable="high_level_node",
                name="go1_high_level",
                namespace=namespace,
                parameters=[params_file, *overrides],
                output="screen",
                condition=UnlessCondition(use_mock_hardware),
            )
        ]

    mock_driver = Node(
        package="go1_bringup",
        executable="mock_high_level",
        name="go1_high_level",
        namespace=namespace,
        parameters=[params_file],
        output="screen",
        condition=IfCondition(use_mock_hardware),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="go1",
                description="Namespace for the Go1 nodes and topics",
            ),
            # Required on purpose: no silent fallback when driving a real robot.
            DeclareLaunchArgument(
                "params_file",
                description="Full path to the Go1 high-level parameters YAML",
            ),
            DeclareLaunchArgument(
                "use_mock_hardware",
                default_value="false",
                description="Run without a robot: a stand-in driver integrates cmd_vel",
            ),
            DeclareLaunchArgument(
                "robot_ip",
                default_value="",
                description="Robot IP; empty = robot_ip from params_file",
            ),
            robot_model,
            OpaqueFunction(function=driver),
            mock_driver,
        ]
    )
