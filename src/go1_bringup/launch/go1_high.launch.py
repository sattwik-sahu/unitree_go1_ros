from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')

    # robot_description + TF for every link, driven by <namespace>/joint_states
    robot_model = IncludeLaunchDescription(
        PathJoinSubstitution(
            [FindPackageShare('go1_description'), 'launch', 'description.launch.py']),
        launch_arguments={'namespace': namespace}.items(),
    )

    driver = Node(
        package='go1_driver',
        executable='high_level_node',
        name='go1_high_level',
        namespace=namespace,
        parameters=[params_file],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='go1',
            description='Namespace for the Go1 nodes and topics',
        ),
        # Required on purpose: no silent fallback when driving a real robot.
        DeclareLaunchArgument(
            'params_file',
            description='Full path to the Go1 high-level parameters YAML',
        ),
        robot_model,
        driver,
    ])
