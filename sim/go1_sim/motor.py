"""The Go1 motor boards: a PD law with feed-forward torque, limited by a torque-speed line.

Per joint, from the latest ``LowCmd``::

    tau = tau_ff + Kp (q* - q) + Kd (dq* - dq)

``q*`` at ``POS_STOP`` drops the position term and ``dq*`` at ``VEL_STOP`` the
velocity term, as on the robot. A motor not in servo mode gives no torque.

The torque is then clipped like Isaac Lab's ``DCMotorCfg``: a motor turning at
speed ``v`` can give at most ``limit * (1 - v / v_max)`` forwards and
``limit * (-1 - v / v_max)`` backwards, and never more than ``limit``.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from go1_sim.protocol import LowCmd, NUM_MOTORS, POS_STOP, SERVO, VEL_STOP


def _per_leg(hip: float, thigh: float, calf: float) -> np.ndarray:
    return np.tile([hip, thigh, calf], NUM_MOTORS // 3).astype(float)


@dataclass
class MotorModel:
    """Limits from Unitree's ``go1_description`` (calf: an extra 1.5:1 reduction)."""

    effort_limit: np.ndarray = field(default_factory=lambda: _per_leg(23.7, 23.7, 35.55))  # Nm
    velocity_limit: np.ndarray = field(default_factory=lambda: _per_leg(30.1, 30.1, 20.06))  # rad/s

    def torque(self, cmd: LowCmd, q: np.ndarray, dq: np.ndarray) -> np.ndarray:
        """Joint torques for measured angles ``q`` and speeds ``dq`` (SDK motor order)."""
        position = np.where(np.abs(cmd.q) < POS_STOP * 0.99, cmd.kp * (cmd.q - q), 0.0)
        velocity = np.where(np.abs(cmd.dq) < VEL_STOP * 0.99, cmd.kd * (cmd.dq - dq), -cmd.kd * dq)
        tau = np.where(cmd.mode == SERVO, cmd.tau + position + velocity, 0.0)
        return self.saturate(tau, dq)

    def saturate(self, tau: np.ndarray, dq: np.ndarray) -> np.ndarray:
        """Clip ``tau`` to what a motor turning at ``dq`` can give."""
        ratio = dq / self.velocity_limit
        upper = np.clip(self.effort_limit * (1.0 - ratio), 0.0, self.effort_limit)
        lower = np.clip(self.effort_limit * (-1.0 - ratio), -self.effort_limit, 0.0)
        return np.clip(tau, lower, upper)
