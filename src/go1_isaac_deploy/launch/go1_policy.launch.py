"""Go1 low-level control + an Isaac Lab / Isaac Sim policy via Isaac ROS Deploy.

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

import copy
import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

RUNTIMES = ('ros2_control', 'nodes')
#: Controllers each runtime loads, in load order (the chain's tail first)
SHARED_CONTROLLERS = ['safety_controller', 'freeze_controller', 'joint_command_broadcaster']
DRIVER = {'ros2_control': 'inference_controller', 'nodes': 'policy_command_controller'}


def node_key(data, node_name):
    """Return the key of ``node_name`` in a ROS 2 params dict (any namespace pattern)."""
    for key in data:
        if key.rsplit('/', 1)[-1] == node_name:
            return key
    return None


def merge(base, overlay):
    """Merge ROS 2 params dicts; overlay wins. Node keys match by node name."""
    out = copy.deepcopy(base)
    for key, value in overlay.items():
        target = node_key(out, key.rsplit('/', 1)[-1]) or key
        out[target] = deep_merge(out.get(target, {}), value)
    return out


def deep_merge(a, b):
    """Recursively merge dict ``b`` into a copy of ``a``."""
    if not (isinstance(a, dict) and isinstance(b, dict)):
        return copy.deepcopy(b)
    out = copy.deepcopy(a)
    for key, value in b.items():
        out[key] = deep_merge(out[key], value) if key in out else copy.deepcopy(value)
    return out


def find_bundle(path):
    """Return the LEAPP bundle YAML for an export folder (or a YAML path itself).

    A LEAPP export holds one ``<task>.yaml`` with top-level ``models`` and
    ``pipeline`` next to its ``.onnx`` files.
    """
    path = os.path.abspath(os.path.expanduser(path))
    if os.path.isfile(path):
        return path
    if not os.path.isdir(path):
        raise RuntimeError(f"policy not found: '{path}' "
                           '(compose: set LEAPP_POLICY_PATH to the LEAPP export folder)')
    bundles = []
    for name in sorted(os.listdir(path)):
        if not name.endswith(('.yaml', '.yml')):
            continue
        try:
            data = load_yaml(os.path.join(path, name))
        except yaml.YAMLError:
            continue
        if isinstance(data, dict) and 'models' in data and 'pipeline' in data:
            bundles.append(os.path.join(path, name))
    if len(bundles) != 1:
        found = ', '.join(os.path.basename(b) for b in bundles) or 'none'
        raise RuntimeError(f"expected exactly one LEAPP bundle YAML in '{path}', found: "
                           f'{found}. Point LEAPP_POLICY_PATH / policy:= at one export '
                           'folder (or at the YAML itself).')
    return bundles[0]


def load_yaml(path):
    """Load a YAML file into a dict."""
    with open(path) as f:
        return yaml.safe_load(f) or {}


def setup(context):
    """Merge the params files, then start low-level control, controllers and graph."""
    cfg = {name: LaunchConfiguration(name).perform(context) for name in (
        'params_file', 'policy_params_file', 'policy', 'runtime', 'namespace',
        'use_mock_hardware', 'source_to_topic', 'controller_spawner_timeout',
        'autostart', 'stand_hold')}
    runtime = cfg['runtime']
    if runtime not in RUNTIMES:
        raise RuntimeError(f"runtime must be one of {RUNTIMES}, got '{runtime}'")
    policy = find_bundle(cfg['policy'])
    print(f'[go1_policy] policy bundle: {policy} (runtime: {runtime})')

    params = merge(load_yaml(cfg['params_file']), load_yaml(cfg['policy_params_file']))
    if runtime == 'ros2_control':
        key = node_key(params, 'inference_controller') or '/**/inference_controller'
        params.setdefault(key, {}).setdefault('ros__parameters', {})['config_path'] = policy

    # One file for the controller manager and every spawner. Kept after launch
    # exits on purpose: the spawners read it while starting.
    merged = tempfile.NamedTemporaryFile(
        'w', prefix='go1_policy_params_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, merged, sort_keys=False)
    merged.close()

    namespace = cfg['namespace']
    actions = [
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('go1_bringup'), 'launch', 'go1_low.launch.py']),
            launch_arguments={
                'params_file': merged.name,
                'namespace': namespace,
                'use_mock_hardware': cfg['use_mock_hardware'],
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
                '--param-file', merged.name,
                '--inactive',
                '--controller-manager-timeout', cfg['controller_spawner_timeout'],
                '--service-call-timeout', cfg['controller_spawner_timeout'],
            ],
            output='screen',
        ),
    ]

    if cfg['autostart'].lower() == 'true':
        actions.append(Node(
            package='go1_isaac_deploy',
            executable='policy',
            name='go1_policy_autostart',
            namespace=namespace,
            arguments=['auto', '--namespace', namespace.strip('/'),
                       '--hold', cfg['stand_hold'],
                       '--wait-timeout', '600'],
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
            f'command/body/velocity:{ns}/cmd_vel',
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
                              choices=list(RUNTIMES),
                              description='ros2_control: policy runs in the control loop; '
                                          'nodes: policy runs in ROS 2 nodes'),
        DeclareLaunchArgument('namespace', default_value='go1',
                              description='Namespace for the Go1 nodes and topics'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='Simulate the robot (mock_components)'),
        DeclareLaunchArgument('source_to_topic', default_value='',
                              description='runtime:=nodes only. Comma-separated '
                                          'source:topic mappings for the policy inputs'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='true: stand up, hold stand_hold s, then start '
                                          'the policy (go1_isaac_deploy policy auto)'),
        DeclareLaunchArgument('stand_hold', default_value='5',
                              description='Seconds to stand before the policy starts'),
        DeclareLaunchArgument('controller_spawner_timeout', default_value='300',
                              description='Seconds to wait for the controller manager '
                                          'and for loading controllers'),
        OpaqueFunction(function=setup),
    ])
