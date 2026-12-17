"""``ros2 run go1_isaac_deploy policy``: hand the Go1 to an Isaac policy and back.

    ros2 run go1_bringup stand up               # first: stand
    ros2 run go1_isaac_deploy policy start      # stand_controller -> policy, blend 0 -> 1
    ros2 run go1_isaac_deploy policy blend 0.5  # set the policy's authority (0..1)
    ros2 run go1_isaac_deploy policy stop       # blend -> 0, back to stand_controller
    ros2 run go1_isaac_deploy policy auto       # stand up, hold, start, then watch

go1_policy.launch.py must be running. ``auto`` is what
``docker compose --profile policy up`` runs.
"""

import argparse
import sys

from go1_bringup.controller_manager import ControllerManagerError
from go1_isaac_deploy.policy import PolicyError, PolicySwitch
from go1_isaac_deploy.startup import Startup
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args


def ratio(text):
    """Parse a blend ratio: a float in [0, 1] (argparse type)."""
    value = float(text)
    if not 0.0 <= value <= 1.0:
        raise argparse.ArgumentTypeError('must be in [0, 1]')
    return value


def parse_args(argv):
    """Parse the command line (ROS arguments removed)."""
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--namespace', default='go1', help='Go1 namespace')
    parser = argparse.ArgumentParser(prog='policy', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    actions = parser.add_subparsers(dest='action', required=True)

    def action(name, help_text):
        return actions.add_parser(name, help=help_text, parents=[common])

    start = action('start', 'hand over from stand_controller to the policy')
    start.add_argument('--blend', type=ratio, default=1.0, help='final blend_ratio')
    start.add_argument('--force', action='store_true',
                       help='start even if stand_controller is not active')

    action('stop', 'blend out and hand back to stand_controller')

    blend = action('blend', "set the policy's authority")
    blend.add_argument('ratio', type=ratio, help='0 = hold the pose, 1 = policy')

    auto = action('auto', 'stand up, hold, start the policy, watch')
    auto.add_argument('--blend', type=ratio, default=1.0, help='final blend_ratio')
    auto.add_argument('--hold', type=float, default=5.0,
                      help='seconds standing before the policy starts')
    auto.add_argument('--wait-timeout', type=float, default=600.0,
                      help='seconds to wait for the controllers to load')
    return parser.parse_args(argv)


def run(node, args):
    """Run the chosen action; return True on success."""
    if args.action == 'auto':
        return Startup(node, args.namespace, hold=args.hold, blend=args.blend,
                       wait_timeout=args.wait_timeout).run()
    policy = PolicySwitch(node)
    log = node.get_logger()
    if args.action == 'start':
        policy.start(args.blend, force=args.force)
        log.info(f'Policy active, blend {args.blend:.2f}.')
    elif args.action == 'stop':
        policy.stop()
        log.info('stand_controller holds the pose. Next: stand down | stand damp')
    else:
        policy.blend(args.ratio)
        log.info(f'blend_ratio -> {args.ratio:.2f}')
    return True


def main():
    """Entry point of ``ros2 run go1_isaac_deploy policy``."""
    args = parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('go1_policy', namespace=args.namespace)
    try:
        ok = run(node, args)
    except (ControllerManagerError, PolicyError) as err:
        node.get_logger().error(str(err))
        ok = False
    except (KeyboardInterrupt, ExternalShutdownException):
        ok = True
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)
