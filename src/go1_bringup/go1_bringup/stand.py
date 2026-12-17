"""
Stand the Go1 up, lay it down, or release it to damping (low-level mode).

Usage::

  ros2 run go1_bringup stand up      # activate stand_controller, rise in 3 s
  ros2 run go1_bringup stand down    # lower in 3 s, then release to damping
  ros2 run go1_bringup stand damp    # release ALL controllers (legs go soft)
"""

import argparse
import sys

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from go1_bringup import JOINTS
from go1_bringup.controller_manager import ControllerManagerClient, ControllerManagerError
import rclpy
from rclpy.action import ActionClient
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectoryPoint

STAND_CONTROLLER = 'stand_controller'
#: (hip, thigh, calf) per leg, in radians
POSES = {
    'up': [0.0, 0.9, -1.8] * 4,      # standing
    'down': [0.0, 1.15, -2.65] * 4,  # lying, legs folded (calf limit is -2.72)
}


class StandError(RuntimeError):
    """The stand motion could not be started or did not finish."""


class Stand:
    """Moves the robot between poses with stand_controller."""

    def __init__(self, node):
        self._node = node
        self._cm = ControllerManagerClient(node)
        self._action = ActionClient(
            node, FollowJointTrajectory, f'{STAND_CONTROLLER}/follow_joint_trajectory')

    def up(self, duration=3.0):
        """Take over the joints and stand up."""
        self._cm.take_over([STAND_CONTROLLER])
        self._move(POSES['up'], duration)

    def down(self, duration=3.0):
        """Take over the joints, lie down, then release to damping."""
        self._cm.take_over([STAND_CONTROLLER])
        self._move(POSES['down'], duration)
        self._cm.release_all()

    def damp(self):
        """Release every controller: the legs go soft."""
        self._cm.release_all()

    def _move(self, pose, duration):
        if not self._action.wait_for_server(timeout_sec=5.0):
            raise StandError(f'{STAND_CONTROLLER} action server not available')
        point = JointTrajectoryPoint(positions=pose)
        point.time_from_start = Duration(sec=int(duration), nanosec=int(duration % 1 * 1e9))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [point]

        handle = self._wait(self._action.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            raise StandError('trajectory goal rejected')
        result = self._wait(handle.get_result_async(), duration + 5.0)
        if result is None:
            raise StandError('timed out waiting for the motion to finish')
        if result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise StandError(f'motion failed: {result.result.error_string}')

    def _wait(self, future, timeout):
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=timeout)
        return future.result()


def main():
    """Entry point of ``ros2 run go1_bringup stand``."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('action', choices=['up', 'down', 'damp'])
    parser.add_argument('--duration', type=float, default=3.0, help='motion time in seconds')
    parser.add_argument('--namespace', default='go1')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('go1_stand', namespace=args.namespace)
    log = node.get_logger()
    stand = Stand(node)
    try:
        if args.action == 'damp':
            stand.damp()
            log.info('Released to damping.')
        else:
            log.info(f'Moving to "{args.action}" over {args.duration:.1f} s ...')
            getattr(stand, args.action)(args.duration)
            log.info('Done.')
        ok = True
    except (ControllerManagerError, StandError) as err:
        log.error(str(err))
        ok = False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)
