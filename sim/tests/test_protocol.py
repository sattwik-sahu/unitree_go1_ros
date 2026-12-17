"""The wire format against packets made and checked by Unitree's own SDK (``data/``).

``*_cmd.bin`` were encoded by the SDK; ``*_state.bin`` were encoded by this module
and decoded correctly by the SDK. Values are the ones listed below.
"""

from pathlib import Path

import numpy as np
import pytest

from go1_sim import protocol as p

DATA = Path(__file__).parent / 'data'
JOINTS = p.Joints(q=np.arange(12) * 0.1 - 0.5, dq=np.arange(12) * -0.2, tau=np.arange(12) * 1.25 - 6)
IMU = p.Imu(quaternion=np.array([0.9, 0.1, 0.2, 0.3]), gyroscope=np.array([0, 0, 0.42]),
            accelerometer=np.array([0, 0, 9.7]), rpy=np.array([0, 0.33, 0]))


def read(name: str) -> bytes:
    return (DATA / name).read_bytes()


def test_decode_low_cmd_from_sdk():
    cmd = p.decode_low_cmd(read('low_cmd.bin'))
    assert cmd is not None
    i = np.arange(11)
    np.testing.assert_array_equal(cmd.mode, [p.SERVO] * 12)
    np.testing.assert_allclose(cmd.q[:11], 0.1 * i, atol=1e-6)
    np.testing.assert_allclose(cmd.dq[:11], -0.5 * i, atol=1e-6)
    np.testing.assert_allclose(cmd.tau, 1.5 * np.arange(12) - 7, atol=1 / 256)
    np.testing.assert_allclose(cmd.kp, 20 + np.arange(12), atol=1 / 32)
    np.testing.assert_allclose(cmd.kd, 0.5 + 0.25 * np.arange(12), atol=1 / 16)
    assert cmd.q[11] >= p.POS_STOP * 0.99 and cmd.dq[11] >= p.VEL_STOP * 0.99


def test_decode_high_cmd_from_sdk():
    cmd = p.decode_high_cmd(read('high_cmd.bin'))
    assert cmd is not None
    assert (cmd.mode, cmd.gait_type) == (2, 1)
    assert cmd.body_height == pytest.approx(-0.05)
    np.testing.assert_allclose(cmd.euler, [0.1, -0.2, 0.3], atol=1e-6)
    np.testing.assert_allclose(cmd.velocity, [0.4, -0.3], atol=1e-6)
    assert cmd.yaw_speed == pytest.approx(0.7)


def test_encode_low_state_matches_sdk_checked_packet():
    packet = p.encode_low_state(JOINTS, IMU, tick=1234, foot_force=np.array([10, 20, 30, 40]))
    assert packet == read('low_state.bin')


def test_encode_high_state_matches_sdk_checked_packet():
    body = p.Body(position=np.array([1.5, -2.0, 0.0]), velocity=np.array([0.4, -0.3, 0.0]), yaw_speed=0.7,
                  body_height=0.25)
    assert p.encode_high_state(JOINTS, IMU, body, mode=2, gait_type=1) == read('high_state.bin')


@pytest.mark.parametrize('decode, name', [(p.decode_low_cmd, 'low_cmd.bin'), (p.decode_high_cmd, 'high_cmd.bin')])
def test_rejects_damaged_packets(decode, name):
    packet = bytearray(read(name))
    packet[30] ^= 0xFF
    assert decode(bytes(packet)) is None
    assert decode(read(name)[:-1]) is None


def test_low_state_lengths():
    assert len(p.encode_low_state(JOINTS, IMU, tick=1)) == p.LOW_STATE_LENGTH
