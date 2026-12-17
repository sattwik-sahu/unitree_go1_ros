"""Turn the simulated trunk's motion into what the Go1's IMU reports."""

from __future__ import annotations

import numpy as np

from go1_sim.protocol import Imu

GRAVITY = np.array([0.0, 0.0, -9.81])


def rotation(q: np.ndarray) -> np.ndarray:
    """Rotation matrix (body to world) of the unit quaternion ``q = (w, x, y, z)``."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rpy(q: np.ndarray) -> np.ndarray:
    """Roll, pitch, yaw (ZYX Euler angles) of ``q = (w, x, y, z)``."""
    w, x, y, z = q
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.array([roll, pitch, yaw])


def read_imu(orientation: np.ndarray, angular_velocity: np.ndarray, acceleration: np.ndarray) -> Imu:
    """IMU readings from the trunk's world-frame orientation, angular velocity and linear acceleration.

    The accelerometer measures specific force: at rest it reads +9.81 m/s^2 along the trunk's up axis.
    """
    q = np.asarray(orientation, dtype=float)
    q = q / np.linalg.norm(q)
    to_body = rotation(q).T
    return Imu(
        quaternion=q,
        gyroscope=to_body @ angular_velocity,
        accelerometer=to_body @ (np.asarray(acceleration) - GRAVITY),
        rpy=rpy(q),
    )
