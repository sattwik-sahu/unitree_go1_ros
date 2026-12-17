r"""Go1 low-level control + an Isaac Lab / Isaac Sim policy via Isaac ROS Deploy.

Starts everything ``go1_low.launch.py`` starts, plus (all loaded INACTIVE):

  * safety_controller, freeze_controller, joint_command_broadcaster
  * ``runtime:=ros2_control`` (default): inference_controller, which runs the
    LEAPP bundle inside the controller manager's update loop
  * ``runtime:=nodes``: the Isaac ROS Deploy inference graph (InputBuilderNode
    -> TritonNode -> OutputBuilderNode) in ``<ns>/policy``, plus
    policy_command_controller, which forwards its JointCommand to the robot

With ``autostart:=true`` (what ``docker compose --profile policy up`` uses), the
robot then stands up, holds for ``stand_hold`` seconds and the policy takes over
(``policy auto``). With ``autostart:=false`` nothing moves until you run::

    ros2 run go1_bringup stand up
    ros2 run go1_isaac_deploy policy start    # hand-off, then blend to the policy
    ros2 run go1_isaac_deploy policy stop     # blend out, back to stand_controller

Launch arguments:
    params_file:         Low-level parameters YAML (required).
    policy_params_file:  Isaac controllers YAML, layered over params_file (required).
    policy:              LEAPP export folder (or its bundle YAML) (required).
    runtime:             ``ros2_control`` | ``nodes``.
    namespace:           Namespace (default ``go1``).
    use_mock_hardware:   ``true`` = no robot needed.
    robot_ip:            Overrides ``robot_ip`` from params_file (default: keep it).
    autostart:           ``true`` = stand up, wait, start the policy automatically.
    stand_hold:          Seconds to stand before the policy starts (default 5).
    source_to_topic:     ``nodes`` only: ``source:topic,...`` overrides for the
                         policy inputs (default: joint_states, IMU, cmd_vel).

Example::

    ros2 launch go1_isaac_deploy go1_policy.launch.py \\
        params_file:=/ros2_ws/config/params.low.yaml \\
        policy_params_file:=/ros2_ws/config/params.policy.yaml \\
        policy:=/ros2_ws/policy autostart:=true
"""

from go1_isaac_deploy.params import find_bundle, load_yaml, merge_params, set_param, write_params
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

#: The controller that feeds the policy into safety_controller, per runtime
DRIVER = {'ros2_control': 'inference_controller', 'nodes': 'policy_command_controller'}
SHARED_CONTROLLERS = ['safety_controller', 'freeze_controller', 'joint_command_broadcaster']


def setup(context):
    """Merge the params files, then start low-level control, controllers and policy."""
    cfg = {name: LaunchConfiguration(name).perform(context) for name in (
        'params_file', 'policy_params_file', 'policy', 'runtime', 'namespace',
        'use_mock_hardware', 'robot_ip', 'source_to_topic', 'controller_spawner_timeout',
        'autostart', 'stand_hold', 'cmd_vel_timeout')}
    runtime = cfg['runtime']
    policy = find_bundle(cfg['policy'])
    print(f'[go1_policy] policy bundle: {policy} (runtime: {runtime})')

    params = merge_params(load_yaml(cfg['params_file']), load_yaml(cfg['policy_params_file']))
    if runtime == 'ros2_control':
        set_param(params, 'inference_controller', 'config_path', policy)
    # One file for the controller manager and every spawner
    params_file = write_params(params)

    namespace = cfg['namespace']
    actions = [
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('go1_bringup'), 'launch', 'go1_low.launch.py']),
            launch_arguments={
                'params_file': params_file,
                'namespace': namespace,
                'use_mock_hardware': cfg['use_mock_hardware'],
                'robot_ip': cfg['robot_ip'],
            }.items(),
        ),
        # inference_controller loads last: it builds the TensorRT engine in
        # on_configure, which can take a while the first time.
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[
                *SHARED_CONTROLLERS, DRIVER[runtime],
                '--controller-manager', 'controller_manager',
                '--param-file', params_file,
                '--inactive',
                '--controller-manager-timeout', cfg['controller_spawner_timeout'],
                '--service-call-timeout', cfg['controller_spawner_timeout'],
            ],
            output='screen',
        ),
    ]

    # The policy reads policy/cmd_vel; the guard zeroes it when cmd_vel goes silent.
    actions.append(Node(
        package='go1_isaac_deploy',
        executable='cmd_vel_guard',
        namespace=namespace,
        parameters=[{'timeout': float(cfg['cmd_vel_timeout'])}],
        output='screen',
    ))

    if cfg['autostart'].lower() == 'true':
        actions.append(Node(
            package='go1_isaac_deploy',
            executable='policy',
            name='go1_policy_autostart',
            namespace=namespace,
            arguments=['auto', '--namespace', namespace.strip('/'),
                       '--hold', cfg['stand_hold']],
            output='screen',
            emulate_tty=True,
        ))

    if runtime == 'nodes':
        ns = '/' + namespace.strip('/') if namespace.strip('/') else ''
        source_to_topic = cfg['source_to_topic'] or ','.join([
            f'state/joint/position:{ns}/joint_states',
            f'state/joint/velocity:{ns}/joint_states',
            f'state/body/rotation:{ns}/imu_sensor_broadcaster/imu',
            f'state/body/angular_velocity:{ns}/imu_sensor_broadcaster/imu',
            f'command/body/velocity:{ns}/policy/cmd_vel',
        ])
        # Outputs keep their default topic: JointCommand -> <ns>/policy/joint_commands,
        # which policy_command_controller subscribes to.
        actions.append(IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('isaac_ros_deploy_bringup'), 'launch',
                 'inference_graph.launch.py']),
            launch_arguments={
                'config_path': policy,
                'namespace': f'{ns}/policy'.lstrip('/'),
                'source_to_topic': source_to_topic,
            }.items(),
        ))
    return actions


def generate_launch_description():
    """Build the launch description."""
    return LaunchDescription([
        DeclareLaunchArgument('params_file',
                              description='Full path to the Go1 low-level parameters YAML'),
        DeclareLaunchArgument('policy_params_file',
                              description='Full path to the Isaac controllers YAML '
                                          '(config/params.policy.yaml)'),
        DeclareLaunchArgument('policy',
                              description='LEAPP export folder of the policy, or its '
                                          'bundle YAML'),
        DeclareLaunchArgument('runtime', default_value='ros2_control',
                              choices=list(DRIVER),
                              description='ros2_control: policy runs in the control loop; '
                                          'nodes: policy runs in ROS 2 nodes'),
        DeclareLaunchArgument('namespace', default_value='go1',
                              description='Namespace for the Go1 nodes and topics'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='Simulate the robot (mock_components)'),
        DeclareLaunchArgument('robot_ip', default_value='',
                              description='Robot IP; empty = robot_ip from params_file'),
        DeclareLaunchArgument('source_to_topic', default_value='',
                              description='runtime:=nodes only. Comma-separated '
                                          'source:topic mappings for the policy inputs'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='true: stand up, hold stand_hold s, then start '
                                          'the policy (go1_isaac_deploy policy auto)'),
        DeclareLaunchArgument('stand_hold', default_value='5',
                              description='Seconds to stand before the policy starts'),
        DeclareLaunchArgument('cmd_vel_timeout', default_value='0.5',
                              description='Seconds without cmd_vel before the policy is '
                                          'commanded to stand still'),
        DeclareLaunchArgument('controller_spawner_timeout', default_value='300',
                              description='Seconds to wait for the controller manager '
                                          'and for loading controllers'),
        OpaqueFunction(function=setup),
    ])
