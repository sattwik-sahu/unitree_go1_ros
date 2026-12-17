"""The Go1's UDP packets, as the Unitree legged SDK (v3.8) puts them on the wire.

The simulator plays the robot, so it *reads* commands and *writes* states:

========  ====  =============================================  =========
Level     Port  Robot reads                                    Robot writes
========  ====  =============================================  =========
low       8007  ``LowCmd``  (614 bytes, compressed)            ``LowState``  (807 bytes, compressed)
high      8082  ``HighCmd`` (129 bytes, the packed C struct)   ``HighState`` (1087 bytes, the packed C struct)
========  ====  =============================================  =========

"Compressed" means the SDK sends some motor fields as scaled ``int16`` instead of
``float``. The layouts below were measured against the SDK's own encoder and
decoder (``libunitree_legged_sdk.a``); ``sim/tests`` keeps those packets.

Every packet ends in a CRC-32 (polynomial 0x04C11DB7, no reflection) of its
first ``len // 4 - 1`` little-endian words. ``HighState`` scrambles it (see ``_hide``).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import struct

import numpy as np

LOW_LEVEL = 0xFF
HIGH_LEVEL = 0xEE
HEAD = b'\xfe\xef'

LOW_CMD_LENGTH = 614
LOW_STATE_LENGTH = 807
HIGH_CMD_LENGTH = 129
HIGH_STATE_LENGTH = 1087

NUM_MOTORS = 12
"""Leg motors, in SDK order: FR, FL, RR, RL x (hip, thigh, calf). The packets carry 20."""

SERVO = 0x0A
"""Motor mode: closed-loop servo. Anything else (0x00) leaves the motor passive."""

POS_STOP = 2.146e9
"""``q`` at or above this means "no position term" (the SDK's ``PosStopF``)."""

VEL_STOP = 16000.0
"""``dq`` at or above this means "no velocity term" (the SDK's ``VelStopF``)."""

_HEADER = 22  # head[2] levelFlag frameReserve SN[2] version[2] bandWidth
_IMU = struct.Struct('<4f3f3f3fb')  # quaternion (w x y z), gyroscope, accelerometer, rpy, temperature

# Low level: one motor command is 27 bytes, one motor state 32 bytes.
_LOW_MOTOR_CMD = struct.Struct('<Bffhhh12x')  # mode q dq tau*256 Kp*32 Kd*16 reserve[3]
_LOW_MOTOR_STATE = struct.Struct('<Bffhhffhb8x')  # mode q dq ddq tauEst*256 q_raw dq_raw ddq_raw temp reserve
_LOW_STATE_BMS = 715  # 24 compressed BMS bytes; byte 3 is the state of charge
_LOW_STATE_FEET = 739  # footForce[4] footForceEst[4] (int16), tick (uint32)

# High level: the packed C structs.
_HIGH_CMD = struct.Struct('<BBBff2f3f2ff')  # mode gaitType speedLevel footRaise bodyHeight pos euler vel yawSpeed
_HIGH_MOTOR_STATE = struct.Struct('<Bfffffffb8x')  # mode q dq ddq tauEst q_raw dq_raw ddq_raw temp reserve
_HIGH_STATE_BMS = 835  # BmsState, 34 bytes; byte 3 is the state of charge
_HIGH_STATE_TAIL = struct.Struct('<4h4hBfBf3ff3ff')
# footForce footForceEst mode progress gaitType footRaiseHeight position bodyHeight velocity yawSpeed


def _crc_table() -> list[int]:
    table = []
    for byte in range(256):
        crc = byte << 24
        for _ in range(8):
            crc = ((crc << 1) ^ 0x04C11DB7 if crc & 0x80000000 else crc << 1) & 0xFFFFFFFF
        table.append(crc)
    return table


_CRC_TABLE = _crc_table()
_HIGH_CRC_KEY = 0xEDCAB9DE


def crc32(data: bytes) -> int:
    """Compute the SDK's CRC over the first ``len(data) // 4 - 1`` little-endian words of ``data``.

    Unitree feeds each word to a bitwise CRC-32/MPEG-2 most significant bit first. That is
    the table-driven CRC-32/MPEG-2 of the words' big-endian bytes.
    """
    words = np.frombuffer(data, dtype='<u4', count=len(data) // 4 - 1)
    crc = 0xFFFFFFFF
    for byte in words.astype('>u4').tobytes():
        crc = ((crc << 8) & 0xFFFFFFFF) ^ _CRC_TABLE[(crc >> 24) ^ byte]
    return crc


def _swap(value: int, i: int, j: int) -> int:
    b = bytearray(value.to_bytes(4, 'little'))
    b[i], b[j] = b[j], b[i]
    return int.from_bytes(b, 'little')


def _hide(crc: int) -> int:
    """High-level states carry their CRC scrambled: the inverse of the SDK's ``decryptCRC``."""
    return _swap(_swap(_swap(crc ^ _HIGH_CRC_KEY, 0, 3), 1, 2), 0, 2)


def _seal(packet: bytearray, hide: bool = False) -> bytes:
    crc = crc32(bytes(packet))
    struct.pack_into('<I', packet, len(packet) - 4, _hide(crc) if hide else crc)
    return bytes(packet)


def _check(packet: bytes, length: int) -> bool:
    return (
        len(packet) == length
        and packet[:2] == HEAD
        and struct.unpack_from('<I', packet, length - 4)[0] == crc32(packet)
    )


@dataclass
class Imu:
    """What the IMU reports, in the trunk frame."""

    quaternion: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))  # w x y z
    gyroscope: np.ndarray = field(default_factory=lambda: np.zeros(3))  # rad/s
    accelerometer: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 9.81]))  # m/s^2
    rpy: np.ndarray = field(default_factory=lambda: np.zeros(3))  # rad

    def pack(self) -> bytes:
        """Return the IMU block as the SDK lays it out."""
        return _IMU.pack(*self.quaternion, *self.gyroscope, *self.accelerometer, *self.rpy, 30)


@dataclass
class Joints:
    """Measured joint angles, speeds and torques, in SDK motor order."""

    q: np.ndarray = field(default_factory=lambda: np.zeros(NUM_MOTORS))
    dq: np.ndarray = field(default_factory=lambda: np.zeros(NUM_MOTORS))
    tau: np.ndarray = field(default_factory=lambda: np.zeros(NUM_MOTORS))


@dataclass
class LowCmd:
    """One command per motor. ``Kp``/``Kd`` in Nm/rad and Nm s/rad, ``tau`` in Nm."""

    mode: np.ndarray
    q: np.ndarray
    dq: np.ndarray
    tau: np.ndarray
    kp: np.ndarray
    kd: np.ndarray

    @classmethod
    def passive(cls) -> LowCmd:
        """Return the command the motors hold before any arrives: none (passive)."""
        zeros = np.zeros(NUM_MOTORS)
        return cls(np.zeros(NUM_MOTORS, dtype=int), zeros.copy(), zeros.copy(), zeros.copy(), zeros.copy(),
                   zeros.copy())


def decode_low_cmd(packet: bytes) -> LowCmd | None:
    """Read a ``LowCmd``; ``None`` if the packet is not one (wrong size, header or CRC)."""
    if not _check(packet, LOW_CMD_LENGTH):
        return None
    rows = [_LOW_MOTOR_CMD.unpack_from(packet, _HEADER + i * _LOW_MOTOR_CMD.size) for i in range(NUM_MOTORS)]
    mode, q, dq, tau, kp, kd = (np.array(column, dtype=float) for column in zip(*rows))
    return LowCmd(mode.astype(int), q, dq, tau / 256.0, kp / 32.0, kd / 16.0)


def encode_low_state(joints: Joints, imu: Imu, tick: int, foot_force: np.ndarray | None = None) -> bytes:
    """Write a ``LowState``. ``tick`` is the robot's millisecond clock; it must change between packets."""
    packet = bytearray(LOW_STATE_LENGTH)
    packet[:4] = HEAD + bytes([LOW_LEVEL, 0])
    packet[_HEADER:_HEADER + _IMU.size] = imu.pack()
    offset = _HEADER + _IMU.size
    tau = np.clip(np.round(joints.tau * 256.0), -32768, 32767).astype(int)
    for i in range(NUM_MOTORS):
        _LOW_MOTOR_STATE.pack_into(packet, offset + i * _LOW_MOTOR_STATE.size, SERVO, joints.q[i], joints.dq[i],
                                   0, tau[i], joints.q[i], joints.dq[i], 0, 30)
    packet[_LOW_STATE_BMS + 3] = 100
    feet = np.zeros(4) if foot_force is None else foot_force
    struct.pack_into('<4h4hI', packet, _LOW_STATE_FEET, *np.clip(feet, 0, 32767).astype(int), 0, 0, 0, 0,
                     tick & 0xFFFFFFFF)
    return _seal(packet)


@dataclass
class HighCmd:
    """The sport-mode command. ``velocity`` is (forward, sideways) in m/s, ``yaw_speed`` in rad/s."""

    mode: int = 0
    gait_type: int = 0
    body_height: float = 0.0
    euler: np.ndarray = field(default_factory=lambda: np.zeros(3))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))
    yaw_speed: float = 0.0


def decode_high_cmd(packet: bytes) -> HighCmd | None:
    """Read a ``HighCmd``; ``None`` if the packet is not one."""
    if not _check(packet, HIGH_CMD_LENGTH):
        return None
    v = _HIGH_CMD.unpack_from(packet, _HEADER)
    return HighCmd(mode=v[0], gait_type=v[1], body_height=v[4], euler=np.array(v[7:10]),
                   velocity=np.array(v[10:12]), yaw_speed=v[12])


@dataclass
class Body:
    """Sport-mode odometry: position in the odometry frame, velocity in the body frame."""

    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # forward, sideways, up
    yaw_speed: float = 0.0
    body_height: float = 0.28


def encode_high_state(joints: Joints, imu: Imu, body: Body, mode: int, gait_type: int) -> bytes:
    """Write a ``HighState``."""
    packet = bytearray(HIGH_STATE_LENGTH)
    packet[:4] = HEAD + bytes([HIGH_LEVEL, 0])
    packet[_HEADER:_HEADER + _IMU.size] = imu.pack()
    offset = _HEADER + _IMU.size
    for i in range(NUM_MOTORS):
        _HIGH_MOTOR_STATE.pack_into(packet, offset + i * _HIGH_MOTOR_STATE.size, SERVO, joints.q[i], joints.dq[i],
                                    0.0, joints.tau[i], joints.q[i], joints.dq[i], 0.0, 30)
    packet[_HIGH_STATE_BMS + 3] = 100
    _HIGH_STATE_TAIL.pack_into(packet, _HIGH_STATE_BMS + 34, 0, 0, 0, 0, 0, 0, 0, 0, mode, 0.0, gait_type, 0.09,
                               *body.position, body.body_height, *body.velocity, body.yaw_speed)
    return _seal(packet, hide=True)
