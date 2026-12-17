# Unitree Go1 ROS 2

ROS 2 **Jazzy** driver for the Unitree Go1, in Docker.

| Mode | What you send | Who balances | Use it for |
|---|---|---|---|
| **High-level** | body velocity (`cmd_vel`) | Unitree's onboard controller | navigation, teleop |
| **Low-level** | per-joint position / velocity / torque / gains (ros2_control) | **you** | custom gaits, RL, MPC |

Both modes publish the robot model (`robot_state_publisher`), `joint_states` and IMU, under the `/go1` namespace.

## Quick start

```bash
git clone --recursive https://github.com/sattwik-sahu/unitree_go1_ros.git
cd unitree_go1_ros
docker compose --profile high up   # high-level
```

Then drive it from the [devcontainer](setup.md):

```bash
ros2 run go1_tools keyboard_teleop
```

!!! tip "No robot? Try low-level in simulation"
    ```bash
    ros2 launch go1_bringup go1_low.launch.py \
      params_file:=/ros2_ws/config/params.low.yaml use_mock_hardware:=true
    ros2 run go1_bringup stand up
    ```

## Packages

| Package | Contents |
|---|---|
| `go1_driver` | high-level node, low-level ros2_control hardware plugin |
| `go1_description` | URDF/xacro + meshes (one model for both modes) |
| `go1_bringup` | launch files, `stand` command |
| `go1_isaac_deploy` | run Isaac Lab / Isaac Sim policies with Isaac ROS Deploy ([Isaac ROS Deploy guide](isaac-deploy.md)) |
| `go1_tools` | keyboard teleop, Foxglove bridge (dev only) |
