"""Velocity command guard: the policy never acts on a stale ``cmd_vel``.

Isaac ROS Deploy keeps the newest command it received. If the teleop or planner
dies mid-walk, the robot would keep walking. This node sits in between:

    cmd_vel  ->  cmd_vel_guard  ->  policy/cmd_vel  ->  policy

It forwards every Twist at once and, when none arrived for ``timeout`` seconds,
publishes zero velocity (repeated at ``rate`` Hz) so the policy stands still.
"""

import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class Guard:
    """The timeout logic, free of ROS so it can be unit-tested."""

    def __init__(self, timeout):
        self.timeout = timeout
        self._last = None

    @property
    def heard(self):
        """Whether any command arrived yet."""
        return self._last is not None

    def received(self, now):
        """Note that a command arrived at ``now`` (s)."""
        self._last = now

    def stale(self, now):
        """Return True if the newest command is older than the timeout, or none came."""
        return self._last is None or now - self._last > self.timeout


class CmdVelGuard(Node):
    """ROS wrapper around :class:`Guard`."""

    def __init__(self):
        super().__init__('cmd_vel_guard')
        timeout = self.declare_parameter('timeout', 0.5).value
        rate = self.declare_parameter('rate', 10.0).value
        self._guard = Guard(timeout)
        self._stopped = False
        self._out = self.create_publisher(Twist, 'policy/cmd_vel', 10)
        self.create_subscription(Twist, 'cmd_vel', self._forward, 10)
        self.create_timer(1.0 / rate, self._check)
        self.get_logger().info(f'cmd_vel -> policy/cmd_vel, zero after {timeout:.2f} s of silence')

    def _forward(self, msg):
        self._guard.received(time.monotonic())
        self._stopped = False
        self._out.publish(msg)

    def _check(self):
        if not self._guard.stale(time.monotonic()):
            return
        if not self._stopped and self._guard.heard:
            self.get_logger().warning('cmd_vel went silent: commanding zero velocity')
        self._stopped = True
        self._out.publish(Twist())


def main():
    """Entry point: ``ros2 run go1_isaac_deploy cmd_vel_guard``."""
    rclpy.init()
    node = CmdVelGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
