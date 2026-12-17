"""A stand-in for Unitree's sport mode (the closed-source walking controller).

The real robot walks with its own firmware, which the simulator cannot copy. In
high-level mode the simulator therefore moves the trunk *kinematically*: it
follows the commanded body velocity with a short lag, and the legs play a
trot animation. That is enough to test everything on the ROS side of the
``HighCmd`` / ``HighState`` link (``cmd_vel``, odometry, TF, IMU, joint states),
but it is not a model of how the real robot walks.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from go1_sim.protocol import Body, HighCmd

WALK = 2

STAND = np.tile([0.0, 0.9, -1.8], 4)
"""Joint angles of the standing robot, SDK order."""

THIGH, CALF = 0.213, 0.213  # link lengths, m
FOOT_RADIUS = 0.02
STAND_HEIGHT = THIGH * np.cos(0.9) + CALF * np.cos(0.9 - 1.8) + FOOT_RADIUS
"""Trunk height above the ground in the stand pose."""

LAG = 0.25
"""Seconds for the body velocity to follow a step in the command (first-order)."""

DIAGONAL = np.array([0.0, np.pi, np.pi, 0.0])
"""Trot phase of each leg (FR, FL, RR, RL): diagonal pairs move together."""


@dataclass
class SportMode:
    """Integrates the commanded motion and returns the trunk pose and joint angles."""

    body: Body = field(default_factory=lambda: Body(position=np.array([0.0, 0.0, STAND_HEIGHT]),
                                                    body_height=STAND_HEIGHT))
    yaw: float = 0.0
    phase: float = 0.0

    def reset(self, x: float, y: float, yaw: float) -> None:
        """Start from where the physical robot stands."""
        self.body = Body(position=np.array([x, y, STAND_HEIGHT]), body_height=STAND_HEIGHT)
        self.yaw, self.phase = yaw, 0.0

    def step(self, cmd: HighCmd, dt: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Advance ``dt`` seconds. Returns world position, orientation ``(w, x, y, z)`` and joint angles."""
        walking = cmd.mode == WALK
        target = np.array([*cmd.velocity, cmd.yaw_speed]) if walking else np.zeros(3)
        current = np.array([*self.body.velocity[:2], self.body.yaw_speed])
        current += (target - current) * min(1.0, dt / LAG)
        self.body.velocity = np.array([current[0], current[1], 0.0])
        self.body.yaw_speed = float(current[2])

        c, s = np.cos(self.yaw), np.sin(self.yaw)
        self.body.position = self.body.position + dt * np.array(
            [c * current[0] - s * current[1], s * current[0] + c * current[1], 0.0])
        self.yaw += dt * current[2]

        speed = float(np.linalg.norm(current[:2]) + 0.2 * abs(current[2]))
        stepping = walking and speed > 0.02
        self.phase = (self.phase + dt * 2 * np.pi * 2.0) % (2 * np.pi) if stepping else 0.0
        orientation = np.array([np.cos(self.yaw / 2), 0.0, 0.0, np.sin(self.yaw / 2)])
        return self.body.position.copy(), orientation, self._legs(current, stepping)

    def _legs(self, velocity: np.ndarray, stepping: bool) -> np.ndarray:
        q = STAND.copy().reshape(4, 3)
        if not stepping:
            return q.ravel()
        leg_phase = self.phase + DIAGONAL
        lift = np.maximum(0.0, np.sin(leg_phase))  # swing half of the cycle
        stride = np.clip(velocity[0], -1.0, 1.0) * 0.25 * np.cos(leg_phase)
        q[:, 1] += -stride - 0.35 * lift
        q[:, 2] += 0.7 * lift
        return q.ravel()
