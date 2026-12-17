"""The simulator's real-time loop: UDP in, physics step, UDP out."""

from __future__ import annotations

from dataclasses import dataclass, field
import gc
import logging
import time

from isaacsim.core.simulation_manager import SimulationManager
import numpy as np

from go1_sim import protocol
from go1_sim.imu import read_imu, rpy
from go1_sim.link import Endpoint
from go1_sim.motor import MotorModel
from go1_sim.recording import Recording
from go1_sim.scene import Go1, LIE
from go1_sim.sport import SportMode

log = logging.getLogger('go1_sim')

STALL = 0.02
"""A step slower than this (s) is reported: the driver gives up after 0.1 s without state."""

COMMAND_TIMEOUT = 0.5
"""Seconds without a ``LowCmd`` before the motors go passive."""


@dataclass
class Stats:
    """What the periodic status line reports."""

    steps: int = 0
    late: int = 0
    step_ms: list[float] = field(default_factory=list)


class Simulator:
    """Plays the Go1's motion controller for whatever driver talks to it.

    The robot starts lying down with passive motors. The first command picks
    the level, as the remote does on the real robot: a ``LowCmd`` gives the
    driver the motors, a ``HighCmd`` starts the sport-mode stand-in.
    """

    def __init__(self, go1: Go1, physics_dt: float, low: Endpoint, high: Endpoint,
                 recording: Recording | None = None):
        self.go1, self.dt = go1, physics_dt
        self.low, self.high = low, high
        self.motor = MotorModel()
        self.sport = SportMode()
        self.recording = recording
        self.level: str | None = None
        self.stats = Stats()
        self._last_command = 0.0
        self._passive_warned = False
        self._velocity = np.zeros(3)
        self._tick = 0

    def lie_down(self, settle: float = 2.0) -> None:
        """Put the robot down on folded legs and let it come to rest, as after power-on.

        The legs are held folded (a soft PD) while the trunk settles onto them, then
        released. Dropped with limp legs instead, they would splay to their joint
        limits, a pose no real Go1 lies in, and a driver connecting during the drop
        would see flopping legs, which Unitree's PowerProtect reads as a power spike.
        """
        self.go1.place([0.0, 0.0, 0.13], [1.0, 0.0, 0.0, 0.0], LIE)
        hold = protocol.LowCmd.passive()
        hold.mode[:], hold.q[:], hold.kp[:], hold.kd[:] = protocol.SERVO, LIE, 20.0, 1.0
        steps = round(settle / self.dt)
        for i in range(steps):
            q, dq = self.go1.joints()
            limp = i > steps * 3 // 4
            self.go1.apply(np.zeros(protocol.NUM_MOTORS) if limp else self.motor.torque(hold, q, dq))
            SimulationManager.step()
        self._velocity = self.go1.trunk()[2]

    def run(self, duration: float | None, report_every: float = 10.0) -> None:
        """Step in real time until ``duration`` (s) passes or the process is stopped."""
        # Isaac Sim keeps millions of Python objects alive. A full garbage collection
        # walks all of them and stalls the loop for ~0.4 s, longer than the driver
        # waits for a state. Freezing them takes them out of every later collection.
        gc.collect()
        gc.freeze()
        start = next_step = next_report = time.monotonic()
        next_report += report_every
        while duration is None or time.monotonic() - start < duration:
            t0 = time.monotonic()
            self.step(time.time())
            self.stats.steps += 1
            took = time.monotonic() - t0
            self.stats.step_ms.append(took * 1e3)
            if took > STALL:
                log.warning('Physics step took %.0f ms (real time needs %.0f ms): the driver may time out.',
                            took * 1e3, self.dt * 1e3)
            next_step += self.dt
            delay = next_step - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.05:  # fell behind: do not try to catch up in a burst
                self.stats.late += 1
                next_step = time.monotonic()
            if time.monotonic() >= next_report:
                self.report(time.monotonic() - start)
                next_report += report_every

    def step(self, now: float) -> None:
        """Read the newest command, apply motor torques, step physics, send the state."""
        if self.low.poll():
            self._last_command = now
            self._select('low')
        if self.high.poll():
            self._select('high')

        q, dq = self.go1.joints()
        position, orientation, linear, angular = self.go1.trunk()
        acceleration = (linear - self._velocity) / self.dt
        self._velocity = linear

        if self.level == 'high':
            position, orientation, q = self.sport.step(self.high.command, self.dt)
            yaw = self.sport.yaw
            c, s = np.cos(yaw), np.sin(yaw)
            v = self.sport.body.velocity
            linear = np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], 0.0])
            angular = np.array([0.0, 0.0, self.sport.body.yaw_speed])
            self.go1.place(position, orientation, q, linear, angular)
            torque = np.zeros(protocol.NUM_MOTORS)
        else:
            torque = self.motor.torque(self._low_command(now), q, dq)
            self.go1.apply(torque)
        SimulationManager.step()

        imu = read_imu(orientation, angular, acceleration)
        joints = protocol.Joints(q=q, dq=dq, tau=torque)
        self._tick += max(1, round(self.dt * 1000))
        if self.level == 'low':
            self.low.send(protocol.encode_low_state(joints, imu, self._tick))
        elif self.level == 'high':
            self.high.send(protocol.encode_high_state(joints, imu, self.sport.body, self.high.command.mode,
                                                      self.high.command.gait_type))
        if self.recording is not None and self.recording.due(now):
            self.recording.add(now, position, orientation, q)

    def _select(self, level: str) -> None:
        if self.level == level:
            return
        if self.level is not None:
            log.warning('Got a %s-level command while in %s level: ignored. Restart the simulator to switch '
                        '(the real robot needs a reboot too).', level, self.level)
            return
        self.level = level
        if level == 'high':
            position, orientation, *_ = self.go1.trunk()
            self.sport.reset(position[0], position[1], rpy(orientation)[2])
            log.info('HIGH level: sport-mode stand-in (kinematic trot). Port %d.', self.high.port)
        else:
            log.info('LOW level: the driver has the motors. Port %d.', self.low.port)

    def _low_command(self, now: float) -> protocol.LowCmd:
        command = self.low.command
        if command is None or now - self._last_command > COMMAND_TIMEOUT:
            if command is not None and not self._passive_warned:
                log.warning('No LowCmd for %.1f s: motors passive.', COMMAND_TIMEOUT)
                self._passive_warned = True
            return protocol.LowCmd.passive()
        self._passive_warned = False
        return command

    def report(self, elapsed: float) -> None:
        """Log rate, timing and command counters."""
        ms = np.array(self.stats.step_ms or [0.0])
        position, *_ = self.go1.trunk()
        log.info('t=%5.0fs level=%-4s steps=%d late=%d step=%.2fms p99=%.2fms cmds low=%d high=%d '
                 'trunk=(%.2f, %.2f, %.2f)', elapsed, self.level or '-', self.stats.steps, self.stats.late,
                 ms.mean(), np.percentile(ms, 99), self.low.received, self.high.received, *position)
        self.stats.step_ms.clear()
