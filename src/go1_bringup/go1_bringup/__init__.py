"""Python helpers for bringing up the Unitree Go1 (low-level mode)."""

#: The 12 Go1 joints, in the order every low-level command uses.
JOINTS = [f'{leg}_{part}_joint'
          for leg in ('FR', 'FL', 'RR', 'RL')
          for part in ('hip', 'thigh', 'calf')]
