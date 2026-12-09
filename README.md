# Unitree Go1 ROS 2

ROS 2 **Jazzy** driver for the Unitree Go1, in Docker, with **high-level** (`cmd_vel`) and **low-level** (ros2_control, per-joint) control.

📖 **Docs: <https://sattwik-sahu.github.io/unitree_go1_ros/>**

## Quick start

```bash
git clone --recursive https://github.com/sattwik-sahu/unitree_go1_ros.git
cd unitree_go1_ros && git lfs pull

# high-level: walk with cmd_vel
docker compose -f docker/compose.go1.yaml --profile high up

# low-level: joint control via ros2_control (joints start in damping)
docker compose -f docker/compose.go1.yaml --profile low up
```

From the devcontainer (`devpod up . --ide openvscode`):

```bash
ros2 run go1_tools keyboard_teleop   # high-level: drive
ros2 run go1_bringup stand up        # low-level: stand / down / damp
```

No robot? Simulate low-level:

```bash
ros2 launch go1_bringup go1_low.launch.py \
  params_file:=/ros2_ws/config/params.low.yaml use_mock_hardware:=true
```

> [!WARNING]
> Low-level control means **you** keep the robot upright. Hang it up for first runs and keep the remote in hand.

## Packages

| Package | Contents |
|---|---|
| `go1_driver` | high-level node, low-level ros2_control hardware plugin |
| `go1_description` | URDF/xacro + meshes (shared by both modes) |
| `go1_bringup` | launch files, `stand` command |
| `go1_tools` | keyboard teleop, Foxglove bridge (dev only) |

## Acknowledgements

- [Unitree legged SDK](https://github.com/unitreerobotics/unitree_legged_sdk) and the Go1 model from [unitree_ros](https://github.com/unitreerobotics/unitree_ros) (BSD-3-Clause)
- [snt-arg/unitree_ros](https://github.com/snt-arg/unitree_ros) as a reference for mapping SDK state to ROS messages
