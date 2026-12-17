"""The automatic startup run by ``docker compose --profile policy up``.

    [1/5] wait for the controllers   [2/5] check the robot answers
    [3/5] stand up                   [4/5] hold the stand
    [5/5] hand over to the policy, then report every change of control

Every step logs what it does: this moves a real robot in low-level mode.
Nothing moves before step 3, and step 3 only runs if the robot answers.
"""

import time

from go1_bringup.controller_manager import ControllerManagerError
from go1_bringup.stand import Stand, STAND_CONTROLLER, StandError
from go1_isaac_deploy.policy import DRIVERS, FREEZE, Mode, PolicyError, PolicySwitch, SAFETY
import rclpy
from sensor_msgs.msg import JointState

RULE = '=' * 72


class Startup:
    """Stand up, hold, start the policy, then watch who controls the joints."""

    def __init__(self, node, namespace, hold=5.0, blend=1.0, wait_timeout=600.0):
        self._node = node
        self._log = node.get_logger()
        self._namespace = namespace
        self._hold = hold
        self._blend = blend
        self._wait_timeout = wait_timeout
        self._policy = PolicySwitch(node)
        self._stand = Stand(node)

    def run(self):
        """Run the whole sequence; return False if it stopped early."""
        self._warn_box(
            'Go1 LOW-LEVEL POLICY STARTUP',
            f'The robot will STAND UP on its own, hold for {self._hold:.0f} s, then the',
            'policy takes over. Keep clear of the legs and keep the remote in hand.',
            'Untested policy? The robot must hang in a harness.',
            'Ctrl-C drops the robot into damping. Stop the policy and lie it down first:',
            '  ros2 run go1_isaac_deploy policy stop && ros2 run go1_bringup stand down')
        if not (self._wait_for_controllers() and self._wait_for_robot()):
            return False
        if not self._stand_up():
            return False
        self._countdown('[4/5] Standing. POLICY TAKES OVER in {} s ...', self._hold)
        if not self._start_policy():
            return False
        self._watch()
        return True

    def _wait_for_controllers(self):
        self._log.info('[1/5] Waiting for the controllers to load ...')
        deadline = time.monotonic() + self._wait_timeout
        next_note = time.monotonic() + 10.0
        missing = []
        while time.monotonic() < deadline:
            states = self._loaded_controllers()
            if states is not None:
                missing = [c for c in (STAND_CONTROLLER, SAFETY) if c not in states]
                if not any(d in states for d in DRIVERS):
                    missing.append(' or '.join(DRIVERS))
                if not missing:
                    self._log.info(f'      Loaded: {", ".join(self._policy.chain(states))}')
                    return True
            if time.monotonic() > next_note:
                waiting = ', '.join(missing) or 'controller manager'
                self._log.info(f'      still waiting for: {waiting}'
                               ' (the first start builds the TensorRT engine: minutes)')
                next_note += 10.0
            self._spin(1.0)
        self._log.error(f'Timed out after {self._wait_timeout:.0f} s waiting for: '
                        f'{", ".join(missing) or "controller manager"}. Nothing was moved. '
                        'Look for controller load errors above.')
        return False

    def _loaded_controllers(self):
        """``{name: state}``, or None while the controller manager is not up."""
        if not self._policy.controllers.wait(timeout=1.0):
            return None
        try:
            return self._policy.controllers.states()
        except ControllerManagerError:
            return None

    def _wait_for_robot(self, timeout=10.0):
        self._log.info('[2/5] Checking the robot answers (joint_states) ...')
        received = []
        sub = self._node.create_subscription(JointState, 'joint_states', received.append, 10)
        deadline = time.monotonic() + timeout
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.1)
        self._node.destroy_subscription(sub)
        if not received:
            self._log.error('No joint_states: is the robot on, wired, and in low-level mode '
                            '(L2+A, L2+B, L1+L2+START)? Nothing was moved.')
            return False
        self._log.info('      Robot state is coming in.')
        return True

    def _stand_up(self):
        self._countdown('[3/5] STANDING UP in {} ...', 3)
        try:
            self._stand.up()
        except (ControllerManagerError, StandError) as err:
            self._log.error(f'Stand-up FAILED ({err}). Releasing all joints to damping.')
            try:
                self._stand.damp()
            except ControllerManagerError as damp_err:
                self._log.error(f'Could not release the joints: {damp_err}')
            return False
        self._log.info('      Standing.')
        return True

    def _start_policy(self):
        self._log.warning(f'[5/5] Starting the policy, blending in to {self._blend:.2f} ...')
        try:
            self._policy.start(self._blend)
        except (ControllerManagerError, PolicyError) as err:
            self._error_box(f'POLICY START FAILED: {err}',
                            f'{STAND_CONTROLLER} holds the robot. Lie it down:',
                            '  ros2 run go1_bringup stand down')
            return False
        self._spin(1.5)  # blend_ratio ramps up
        self._info_box(
            f'POLICY ACTIVE (blend {self._blend:.2f}). Drive it with geometry_msgs/Twist on',
            f'  /{self._namespace}/cmd_vel     e.g. ros2 run go1_tools keyboard_teleop',
            f'Stop:  ros2 run go1_isaac_deploy policy stop   ({STAND_CONTROLLER} holds)',
            '       ros2 run go1_bringup stand down')
        return True

    def _watch(self):
        last = Mode.POLICY
        while rclpy.ok():
            try:
                mode = self._policy.mode()
            except ControllerManagerError as err:
                if last is not None:
                    self._log.error(f'Lost the controller manager: {err}')
                mode = None
            if mode is not None and mode != last:
                self._report(mode)
            last = mode
            self._spin(0.5)

    def _report(self, mode):
        if mode == Mode.FROZEN:
            self._error_box('SAFETY TRIPPED: joint velocities left the allowed range.',
                            f'{FREEZE} is holding the joints. The policy is OFF.',
                            'Recover: ros2 run go1_isaac_deploy policy stop',
                            '         ros2 run go1_bringup stand down')
        elif mode == Mode.STAND:
            self._log.warning(f'Policy is OFF. {STAND_CONTROLLER} holds the pose '
                              '(policy start | stand down | stand damp).')
        elif mode == Mode.DAMPING:
            self._log.warning('No controller commands the joints: the legs are in DAMPING.')
        else:
            self._log.info('Policy is running again.')

    def _countdown(self, template, seconds):
        for i in range(int(round(seconds)), 0, -1):
            self._log.warning(template.format(i))
            self._spin(1.0)

    def _spin(self, seconds):
        """Wait ``seconds`` while still serving callbacks."""
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            rclpy.spin_once(self._node, timeout_sec=min(0.1, left))

    # rclpy fixes a call site's severity on first use: one method per level.
    def _info_box(self, *lines):
        self._log.info(box(lines))

    def _warn_box(self, *lines):
        self._log.warning(box(lines))

    def _error_box(self, *lines):
        self._log.error(box(lines))


def box(lines):
    """Frame ``lines`` so they stand out in the launch output."""
    return '\n'.join(['', RULE, *(f'  {line}' for line in lines), RULE])
