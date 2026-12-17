"""Stand-in for the high-level driver: run go1_high.launch.py without a robot.

Same parameters and topics as ``go1_driver/high_level_node``: ``cmd_vel`` in
(clamped to ``max_vx`` / ``max_vy`` / ``max_wz``, zeroed after
``cmd_vel_timeout``); ``odom``, ``imu``, ``joint_states`` and TF
``odom -> base_link`` out. The body follows the command perfectly and the legs
stay in the standing pose: it tests the ROS side, not the robot.
"""

import math

from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from go1_bringup import JOINTS
from go1_bringup.stand import POSES
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster

STAND_HEIGHT = 0.3  # m, base_link above the ground when standing


class MockHighLevel(Node):
    """Integrates cmd_vel into odometry and publishes the high-level driver's topics."""

    def __init__(self):
        super().__init__('go1_high_level')
        p = self.declare_parameter
        self._limits = (p('max_vx', 0.4).value, p('max_vy', 0.2).value, p('max_wz', 1.0).value)
        self._cmd_timeout = p('cmd_vel_timeout', 0.25).value
        self._odom_frame = p('odom_frame', 'odom').value
        self._base_frame = p('base_frame', 'base_link').value
        self._imu_frame = p('imu_frame', 'imu_link').value
        self._publish_tf = p('publish_tf', True).value
        rate = p('state_publish_rate', 50.0).value
        # Accepted so params.high.yaml loads unchanged; unused without a robot
        for name, default in (('state_timeout', 0.5), ('low_battery_warn_percent', 25),
                              ('robot_ip', ''), ('robot_port', 0), ('local_port', 0)):
            p(name, default)

        self._x = self._y = self._yaw = 0.0
        self._cmd = Twist()
        self._last_cmd = self.get_clock().now()
        self._last_step = self.get_clock().now()

        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)
        self._odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self._imu_pub = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self._joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self._tf = TransformBroadcaster(self)
        self.create_timer(1.0 / rate, self._step)
        self.get_logger().warning('MOCK high-level driver: no robot is connected.')

    def _on_cmd_vel(self, msg):
        vx, vy, wz = self._limits
        self._cmd = Twist()
        self._cmd.linear.x = clamp(msg.linear.x, vx)
        self._cmd.linear.y = clamp(msg.linear.y, vy)
        self._cmd.angular.z = clamp(msg.angular.z, wz)
        self._last_cmd = self.get_clock().now()

    def _step(self):
        now = self.get_clock().now()
        dt = (now - self._last_step).nanoseconds * 1e-9
        self._last_step = now
        if (now - self._last_cmd).nanoseconds * 1e-9 > self._cmd_timeout:
            self._cmd = Twist()
        vx, vy, wz = self._cmd.linear.x, self._cmd.linear.y, self._cmd.angular.z
        cos, sin = math.cos(self._yaw), math.sin(self._yaw)
        self._x += (vx * cos - vy * sin) * dt
        self._y += (vx * sin + vy * cos) * dt
        self._yaw += wz * dt
        stamp = now.to_msg()
        quat = yaw_to_quaternion(self._yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.position.z = STAND_HEIGHT
        odom.pose.pose.orientation = quat
        odom.twist.twist = self._cmd
        self._odom_pub.publish(odom)

        if self._publish_tf:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x = self._x
            tf.transform.translation.y = self._y
            tf.transform.translation.z = STAND_HEIGHT
            tf.transform.rotation = quat
            self._tf.sendTransform(tf)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self._imu_frame
        imu.orientation = quat
        imu.angular_velocity.z = wz
        imu.linear_acceleration.z = 9.81
        self._imu_pub.publish(imu)

        joints = JointState(name=JOINTS, position=POSES['up'])
        joints.header.stamp = stamp
        self._joint_pub.publish(joints)


def clamp(value, limit):
    """Clamp ``value`` to ``[-limit, limit]``."""
    return max(-limit, min(limit, value))


def yaw_to_quaternion(yaw):
    """Quaternion message for a rotation of ``yaw`` about z."""
    return Quaternion(z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def main():
    """Entry point of ``ros2 run go1_bringup mock_high_level``."""
    rclpy.init()
    node = MockHighLevel()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
