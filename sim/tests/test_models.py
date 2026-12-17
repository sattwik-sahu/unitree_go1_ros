"""Motor law, IMU and the sport-mode stand-in."""

import numpy as np
import pytest

from go1_sim import protocol as p
from go1_sim.imu import read_imu, rpy
from go1_sim.motor import MotorModel
from go1_sim.sport import STAND, STAND_HEIGHT, SportMode


def command(**values) -> p.LowCmd:
    cmd = p.LowCmd.passive()
    cmd.mode[:] = p.SERVO
    for name, value in values.items():
        getattr(cmd, name)[:] = value
    return cmd


def test_pd_law():
    tau = MotorModel().torque(command(q=1.0, dq=0.5, tau=0.2, kp=20.0, kd=0.5), np.full(12, 0.9), np.zeros(12))
    np.testing.assert_allclose(tau, 0.2 + 20 * 0.1 + 0.5 * 0.5)


def test_stop_values_drop_terms():
    cmd = command(q=p.POS_STOP, dq=p.VEL_STOP, kp=80.0, kd=2.0)
    tau = MotorModel().torque(cmd, np.full(12, 0.5), np.full(12, 1.0))
    np.testing.assert_allclose(tau, -2.0)  # damping only


def test_passive_motor_gives_no_torque():
    tau = MotorModel().torque(p.LowCmd.passive(), np.ones(12), np.ones(12))
    np.testing.assert_array_equal(tau, 0.0)


def test_torque_speed_line():
    motor = MotorModel()
    big = command(tau=1000.0)
    np.testing.assert_allclose(motor.torque(big, np.zeros(12), np.zeros(12)), motor.effort_limit)
    # at half the speed limit, only half the torque is left in the direction of motion
    half = motor.velocity_limit / 2
    np.testing.assert_allclose(motor.torque(big, np.zeros(12), half), motor.effort_limit / 2)
    # braking against the motion still gets the full limit
    np.testing.assert_allclose(motor.torque(command(tau=-1000.0), np.zeros(12), half), -motor.effort_limit)


def test_imu_at_rest_and_tilted():
    level = read_imu(np.array([1.0, 0, 0, 0]), np.zeros(3), np.zeros(3))
    np.testing.assert_allclose(level.accelerometer, [0, 0, 9.81])
    pitch = 0.3
    q = np.array([np.cos(pitch / 2), 0, np.sin(pitch / 2), 0])
    tilted = read_imu(q, np.array([0, 0, 1.0]), np.zeros(3))
    assert rpy(q)[1] == pytest.approx(pitch)
    np.testing.assert_allclose(np.linalg.norm(tilted.accelerometer), 9.81)
    np.testing.assert_allclose(tilted.gyroscope, [-np.sin(pitch), 0, np.cos(pitch)], atol=1e-12)


def test_sport_mode_follows_velocity():
    sport = SportMode()
    walk = p.HighCmd(mode=2, velocity=np.array([0.5, 0.0]), yaw_speed=0.0)
    for _ in range(1000):  # 2 s at 500 Hz
        position, _, q = sport.step(walk, 0.002)
    assert sport.body.velocity[0] == pytest.approx(0.5, abs=0.01)
    assert 0.6 < position[0] < 1.0  # about 2 s at 0.5 m/s, minus the start-up lag
    assert position[2] == pytest.approx(STAND_HEIGHT)
    assert not np.allclose(q, STAND)  # legs are stepping


def test_sport_mode_idle_stands_still():
    sport = SportMode()
    position, orientation, q = sport.step(p.HighCmd(mode=0, velocity=np.array([1.0, 0.0])), 0.002)
    np.testing.assert_allclose(position[:2], 0.0)
    np.testing.assert_allclose(q, STAND)
    np.testing.assert_allclose(orientation, [1, 0, 0, 0])
