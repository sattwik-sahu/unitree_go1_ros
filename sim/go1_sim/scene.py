"""The Isaac Sim stage: ground, light and the Go1 imported from its URDF.

Import this module only after ``SimulationApp`` has started (see ``app.py``).
"""

from __future__ import annotations

import hashlib
from pathlib import Path

import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.objects import DistantLight, DomeLight, GroundPlane
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager
import numpy as np
import omni.kit.app

JOINTS = [f'{leg}_{part}_joint' for leg in ('FR', 'FL', 'RR', 'RL') for part in ('hip', 'thigh', 'calf')]
"""Joint names in SDK motor order."""

ROBOT = '/World/go1'
LIE = np.tile([0.0, 1.15, -2.65], 4)
"""Folded legs, as the robot sits after power-on."""


def import_urdf(urdf: Path, package_path: Path, cache: Path) -> str:
    """Convert ``urdf`` to USD once; later runs reuse the result. Returns the USD path."""
    key = hashlib.sha1(urdf.read_bytes()).hexdigest()[:12]
    out = cache / key
    usd = out / 'go1' / 'go1.usda'
    if usd.exists():
        return str(usd)
    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate('isaacsim.robot.schema', True)
    from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig

    config = URDFImporterConfig(
        urdf_path=str(urdf),
        usd_path=str(out),
        merge_fixed_joints=True,  # rotors, feet and sensor frames fold into the links that carry them
        ros_package_paths=[{'name': 'go1_description', 'path': str(package_path)}],
        fix_base=False,
        joint_drive_type='force',
        joint_target_type='none',  # torque control: the motor model in motor.py is the only actuator
        override_joint_stiffness=0.0,
        override_joint_damping=0.0,
    )
    return URDFImporter(config).import_urdf()


class Go1:
    """The simulated robot, read and driven in SDK motor order."""

    def __init__(self, articulation: Articulation, armature: float, friction: float):
        self._robot = articulation
        self._dofs = articulation.get_dof_indices(JOINTS).numpy()
        n = len(JOINTS)
        self._robot.set_dof_gains(stiffnesses=np.zeros((1, n)), dampings=np.zeros((1, n)), dof_indices=self._dofs)
        self._robot.set_dof_armatures(np.full((1, n), armature), dof_indices=self._dofs)
        self._robot.set_dof_friction_properties(static_frictions=np.full((1, n), friction),
                                                dynamic_frictions=np.full((1, n), friction),
                                                dof_indices=self._dofs)
        self._robot.set_dof_max_efforts(np.full((1, n), 1e3), dof_indices=self._dofs)  # motor.py limits torque

    def joints(self) -> tuple[np.ndarray, np.ndarray]:
        """Joint angles and speeds."""
        q = self._robot.get_dof_positions(dof_indices=self._dofs).numpy()[0]
        dq = self._robot.get_dof_velocities(dof_indices=self._dofs).numpy()[0]
        return q, dq

    def trunk(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """World position, orientation ``(w, x, y, z)``, linear and angular velocity of the trunk."""
        position, orientation = self._robot.get_world_poses()
        linear, angular = self._robot.get_velocities()
        return (position.numpy()[0], orientation.numpy()[0], linear.numpy()[0], angular.numpy()[0])

    def apply(self, torque: np.ndarray) -> None:
        """Apply joint torques (Nm, SDK order) for the next physics step."""
        self._robot.set_dof_efforts(torque[None], dof_indices=self._dofs)

    def place(self, position, orientation, q, linear=(0, 0, 0), angular=(0, 0, 0), dq=None) -> None:
        """Teleport the robot. Used at start, and every step in sport mode."""
        self._robot.set_world_poses(positions=[position], orientations=[orientation])
        self._robot.set_velocities(linear_velocities=[linear], angular_velocities=[angular])
        self._robot.set_dof_positions(np.asarray(q)[None], dof_indices=self._dofs)
        self._robot.set_dof_velocities(np.zeros((1, len(JOINTS))) if dq is None else np.asarray(dq)[None],
                                       dof_indices=self._dofs)


def build(usd: str, engine: str, physics_dt: float, device: str) -> Articulation:
    """Build a fresh stage with the ground, lights and the robot; return its articulation."""
    stage_utils.create_new_stage()
    stage_utils.set_stage_up_axis('Z')
    stage_utils.set_stage_units(meters_per_unit=1.0)
    GroundPlane('/World/ground')
    DomeLight('/World/sky').set_intensities(600.0)
    DistantLight('/World/sun').set_intensities(2500.0)
    variant = 'mujoco' if engine == 'newton' else 'physx'  # the converter writes one physics flavour per engine
    stage_utils.add_reference_to_stage(usd_path=usd, path=ROBOT, variants=[('Physics', variant)])
    SimulationManager.setup_simulation(dt=physics_dt, device=device)
    return Articulation(f'{ROBOT}/Geometry/base_link')
