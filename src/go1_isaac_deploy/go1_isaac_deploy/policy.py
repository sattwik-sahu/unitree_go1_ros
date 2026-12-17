"""Hand the joints from stand_controller to the policy chain and back."""

import time

from geometry_msgs.msg import Twist
from go1_bringup.controller_manager import ControllerManagerClient
from go1_bringup.stand import STAND_CONTROLLER
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy

SAFETY = 'safety_controller'
FREEZE = 'freeze_controller'
#: The controller that feeds the policy into safety_controller, per runtime
DRIVERS = ('inference_controller', 'policy_command_controller')
#: Optional: publishes the policy's commands
COMMAND_BROADCASTER = 'joint_command_broadcaster'
#: Seconds for blend_ratio to ramp to 0 (max_blend_ratio_speed is 1.0 per s)
RAMP_DOWN = 1.5


class PolicyError(RuntimeError):
    """The policy could not be started, stopped or blended."""


class Mode:
    """Who commands the joints."""

    POLICY = 'policy'
    STAND = 'stand'
    FROZEN = 'frozen'
    DAMPING = 'damping'


class PolicySwitch:
    """Starts, stops and blends the policy chain (safety_controller + driver)."""

    def __init__(self, node):
        self._node = node
        self.controllers = ControllerManagerClient(node)
        self._set_params = node.create_client(SetParameters, f'{SAFETY}/set_parameters')
        self._cmd_vel = node.create_publisher(Twist, 'cmd_vel', 10)

    def chain(self, states):
        """Return the controllers to activate for the policy (safety, driver, broadcaster)."""
        driver = next((d for d in DRIVERS if d in states), None)
        if driver is None or SAFETY not in states:
            raise PolicyError(f'{SAFETY} and one of {", ".join(DRIVERS)} must be loaded: '
                              'start go1_isaac_deploy go1_policy.launch.py')
        return [SAFETY, driver] + ([COMMAND_BROADCASTER] if COMMAND_BROADCASTER in states else [])

    def mode(self, states=None):
        """Return the current :class:`Mode`."""
        states = self.controllers.states() if states is None else states
        if states.get(FREEZE) == 'active':
            return Mode.FROZEN
        if states.get(SAFETY) == 'active':
            return Mode.POLICY
        if states.get(STAND_CONTROLLER) == 'active':
            return Mode.STAND
        return Mode.DAMPING

    def start(self, blend=1.0, force=False):
        """Hand over from stand_controller, holding the pose, then blend in to ``blend``.

        safety_controller starts at blend 0, so it holds the pose it was
        activated in. One zero ``cmd_vel`` gives the policy its first command.
        If the final blend fails, the joints go back to stand_controller.
        """
        states = self.controllers.states()
        chain = self.chain(states)
        if states.get(STAND_CONTROLLER) != 'active' and not force:
            raise PolicyError(f'{STAND_CONTROLLER} is not active: stand the robot up first '
                              '(ros2 run go1_bringup stand up), or pass --force')
        self.blend(0.0)
        self.controllers.take_over(chain)
        self._cmd_vel.publish(Twist())
        time.sleep(0.5)
        try:
            self.blend(blend)
        except PolicyError:
            self.controllers.take_over([STAND_CONTROLLER])
            raise

    def stop(self):
        """Blend out, then give the joints back to stand_controller (holds the pose)."""
        states = self.controllers.states()
        if states.get(SAFETY) == 'active':
            self.blend(0.0)
            time.sleep(RAMP_DOWN)
        self.controllers.take_over([STAND_CONTROLLER])

    def blend(self, ratio):
        """Set safety_controller's ``blend_ratio`` (0 = hold the pose, 1 = policy)."""
        if not 0.0 <= ratio <= 1.0:
            raise PolicyError(f'blend ratio must be in [0, 1], got {ratio}')
        if not self._set_params.wait_for_service(timeout_sec=5.0):
            raise PolicyError(f'{SAFETY} is not running')
        req = SetParameters.Request(parameters=[Parameter(
            name='blend_ratio',
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=ratio))])
        future = self._set_params.call_async(req)
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=5.0)
        res = future.result()
        if res is None or not res.results[0].successful:
            reason = 'no response' if res is None else res.results[0].reason
            raise PolicyError(f'could not set blend_ratio to {ratio}: {reason}')
