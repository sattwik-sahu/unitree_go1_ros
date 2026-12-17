"""A run's trunk and joint motion, saved so it can be rendered after the fact.

Rendering every frame live would slow the physics below real time, and the
driver and policy on the other end of the UDP link run on the wall clock. So
``go1_sim run --record`` only logs the motion, and ``go1_sim render`` films it
later at any resolution.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class Recording:
    """Samples at a fixed rate: wall-clock time (s), trunk position and orientation (w x y z), joint angles."""

    rate: float = 30.0
    time: list[float] = field(default_factory=list)
    position: list[np.ndarray] = field(default_factory=list)
    orientation: list[np.ndarray] = field(default_factory=list)
    joints: list[np.ndarray] = field(default_factory=list)

    def due(self, t: float) -> bool:
        """Return True when a sample should be taken at ``t`` (s)."""
        return not self.time or t - self.time[-1] >= 1.0 / self.rate - 1e-9

    def add(self, t: float, position, orientation, joints) -> None:
        """Store one sample."""
        self.time.append(t)
        self.position.append(np.asarray(position, dtype=np.float32))
        self.orientation.append(np.asarray(orientation, dtype=np.float32))
        self.joints.append(np.asarray(joints, dtype=np.float32))

    def save(self, path: Path) -> None:
        """Write the samples to an ``.npz`` file."""
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path, rate=self.rate, time=np.array(self.time), position=np.array(self.position),
                            orientation=np.array(self.orientation), joints=np.array(self.joints))

    @classmethod
    def load(cls, path: Path) -> Recording:
        """Read a recording written by :meth:`save`."""
        data = np.load(path)
        return cls(rate=float(data['rate']), time=list(data['time']), position=list(data['position']),
                   orientation=list(data['orientation']), joints=list(data['joints']))

    def __len__(self) -> int:
        return len(self.time)
