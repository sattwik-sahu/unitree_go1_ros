"""Blocking client for the ros2_control controller manager."""

from controller_manager_msgs.srv import ListControllers, SwitchController
import rclpy
from rclpy.duration import Duration

#: Broadcasters only read state: they stay active whoever commands the joints.
BROADCASTERS = frozenset({'joint_state_broadcaster', 'imu_sensor_broadcaster'})


class ControllerManagerError(RuntimeError):
    """A controller manager service is unavailable or refused a request."""


class ControllerManagerClient:
    """List and switch controllers of ``<node namespace>/controller_manager``."""

    def __init__(self, node, name='controller_manager', timeout=10.0):
        self._node = node
        self._timeout = timeout
        self._list = node.create_client(ListControllers, f'{name}/list_controllers')
        self._switch = node.create_client(SwitchController, f'{name}/switch_controller')

    def wait(self, timeout):
        """Return True once the controller manager answers, False after ``timeout`` s."""
        return self._list.wait_for_service(timeout_sec=timeout)

    def states(self):
        """Return ``{controller name: state}`` of every loaded controller."""
        res = self._call(self._list, ListControllers.Request(), self._timeout)
        return {c.name: c.state for c in res.controller}

    def switch(self, activate=(), deactivate=(), strict=True):
        """Activate and deactivate controllers in one atomic switch."""
        req = SwitchController.Request()
        req.activate_controllers = list(activate)
        req.deactivate_controllers = list(deactivate)
        req.strictness = (SwitchController.Request.STRICT if strict
                          else SwitchController.Request.BEST_EFFORT)
        req.timeout = Duration(seconds=self._timeout).to_msg()
        if not self._call(self._switch, req, self._timeout + 5.0).ok:
            raise ControllerManagerError(
                f'switch refused (activate {list(activate)}, deactivate {list(deactivate)}):'
                ' see the controller manager log')

    def take_over(self, controllers):
        """Activate ``controllers`` and deactivate every other commanding controller."""
        states = self.states()
        missing = [c for c in controllers if c not in states]
        if missing:
            raise ControllerManagerError(f'not loaded: {", ".join(missing)}')
        deactivate = [n for n in active_commanders(states) if n not in controllers]
        activate = [c for c in controllers if states[c] != 'active']
        if activate or deactivate:
            self.switch(activate, deactivate)

    def release_all(self):
        """Deactivate every commanding controller: the joints go to damping."""
        deactivate = active_commanders(self.states())
        if deactivate:
            self.switch(deactivate=deactivate)

    def _call(self, client, request, timeout):
        if not client.wait_for_service(timeout_sec=5.0):
            raise ControllerManagerError(f'{client.srv_name} not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=timeout)
        if future.result() is None:
            raise ControllerManagerError(f'{client.srv_name} timed out')
        return future.result()


def active_commanders(states):
    """Names of the active controllers, broadcasters excluded."""
    return [n for n, s in states.items() if s == 'active' and n not in BROADCASTERS]
