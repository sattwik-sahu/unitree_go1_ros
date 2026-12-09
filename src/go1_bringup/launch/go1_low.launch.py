"""Go1 LOW-level control with ros2_control.

Starts robot_state_publisher, the controller manager (Go1LowLevelHardware) and:
  * joint_state_broadcaster  -> <ns>/joint_states
  * imu_sensor_broadcaster   -> <ns>/imu_sensor_broadcaster/imu
  * stand_controller, position/velocity/effort/kp/kd_controller -> loaded
    INACTIVE (joints stay in damping until you activate one)

Then: `ros2 run go1_bringup stand up | down | damp`.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')

    robot_model = IncludeLaunchDescription(
        PathJoinSubstitution(
            [FindPackageShare('go1_description'), 'launch', 'description.launch.py']),
        launch_arguments={
            'namespace': namespace,
            'use_mock_hardware': use_mock_hardware,
        }.items(),
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=namespace,
        parameters=[params_file],
        # URDF comes from robot_state_publisher's topic in the same namespace
        remappings=[('~/robot_description', 'robot_description')],
        output='screen',
    )

    def spawner(*controllers, inactive=False):
        args = [*controllers, '--controller-manager', 'controller_manager',
                '--param-file', params_file]
        if inactive:
            args.append('--inactive')
        return Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=args,
            output='screen',
        )

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='go1',
            description='Namespace for the Go1 nodes and topics'),
        # Required on purpose: no silent fallback when driving a real robot.
        DeclareLaunchArgument(
            'params_file',
            description='Full path to the Go1 low-level parameters YAML'),
        DeclareLaunchArgument(
            'use_mock_hardware', default_value='false',
            description='Simulate the robot (mock_components) - no robot needed'),
        robot_model,
        controller_manager,
        spawner('joint_state_broadcaster', 'imu_sensor_broadcaster'),
        spawner('stand_controller', 'position_controller', 'velocity_controller',
                'effort_controller', 'kp_controller', 'kd_controller', inactive=True),
    ])
