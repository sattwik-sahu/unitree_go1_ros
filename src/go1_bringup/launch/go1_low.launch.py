"""Go1 LOW-level control with ros2_control.

Starts, in ``<namespace>``:
  * robot_state_publisher (URDF incl. the ``<ros2_control>`` block)
  * controller_manager running Go1LowLevelHardware (or mock hardware)
  * joint_state_broadcaster  -> ``<ns>/joint_states``
  * imu_sensor_broadcaster   -> ``<ns>/imu_sensor_broadcaster/imu``
  * stand_controller, position/velocity/effort/kp/kd_controller, loaded
    INACTIVE (joints stay in damping until you activate one)

The robot's UDP endpoint (``robot_ip``, ``robot_port``, ``local_port``) is read
from the ``go1_hardware`` block of ``params_file`` and baked into the URDF:
ros2_control hardware plugins only get parameters from the URDF. The
``robot_ip`` argument overrides the file, e.g. ``127.0.0.1`` for the simulator.

Launch arguments:
    params_file:        Low-level parameters YAML (required).
    namespace:          Namespace for nodes and topics (default ``go1``).
    use_mock_hardware:  ``true`` = no robot needed.
    robot_ip:           Overrides ``robot_ip`` from params_file (default: keep it).

Example::

    ros2 launch go1_bringup go1_low.launch.py \\
        params_file:=/ros2_ws/config/params.low.yaml
    ros2 run go1_bringup stand up     # then: down | damp
"""

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

#: Keys copied from the params file's ``go1_hardware`` block into the URDF.
UDP_KEYS = ("robot_ip", "robot_port", "local_port")


def read_hardware_params(params_file):
    """Return the ``go1_hardware`` block of a ROS 2 params YAML as ``{str: str}``.

    Accepts any namespace pattern for the node key (``go1_hardware``,
    ``/**/go1_hardware``, ``/go1/go1_hardware``). Missing keys are left out so
    the xacro defaults apply.
    """
    with open(params_file) as f:
        data = yaml.safe_load(f) or {}
    for key, value in data.items():
        if key.rsplit("/", 1)[-1] == "go1_hardware":
            params = (value or {}).get("ros__parameters", {})
            return {k: str(params[k]) for k in UDP_KEYS if k in params}
    return {}


def robot_model(context):
    """Include description.launch.py with the UDP settings from params_file."""
    params_file = LaunchConfiguration("params_file").perform(context)
    udp = read_hardware_params(params_file)
    robot_ip = LaunchConfiguration("robot_ip").perform(context)
    if robot_ip:
        udp["robot_ip"] = robot_ip
    return [
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare("go1_description"), "launch", "description.launch.py"]
            ),
            launch_arguments={
                "namespace": LaunchConfiguration("namespace"),
                "use_mock_hardware": LaunchConfiguration("use_mock_hardware"),
                **udp,
            }.items(),
        )
    ]


def generate_launch_description():
    """Build the launch description."""
    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("params_file")

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace=namespace,
        parameters=[params_file],
        # URDF comes from robot_state_publisher's topic in the same namespace
        remappings=[("~/robot_description", "robot_description")],
        output="screen",
    )

    def spawner(*controllers, inactive=False):
        """Spawner node that loads (and, unless inactive, activates) controllers."""
        args = [
            *controllers,
            "--controller-manager",
            "controller_manager",
            "--param-file",
            params_file,
        ]
        if inactive:
            args.append("--inactive")
        return Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace,
            arguments=args,
            output="screen",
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
                description="Full path to the Go1 low-level parameters YAML",
            ),
            DeclareLaunchArgument(
                "use_mock_hardware",
                default_value="false",
                description="Simulate the robot (mock_components) - no robot needed",
            ),
            DeclareLaunchArgument(
                "robot_ip",
                default_value="",
                description="Robot IP; empty = robot_ip from params_file",
            ),
            OpaqueFunction(function=robot_model),
            controller_manager,
            spawner("joint_state_broadcaster", "imu_sensor_broadcaster"),
            spawner(
                "stand_controller",
                "position_controller",
                "velocity_controller",
                "effort_controller",
                "kp_controller",
                "kd_controller",
                inactive=True,
            ),
        ]
    )
