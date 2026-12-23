# Unitree Go1 ROS 2

[![CI](https://github.com/sattwik-sahu/unitree_go1_ros/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/sattwik-sahu/unitree_go1_ros/actions/workflows/ci.yml)
[![Docs](https://github.com/sattwik-sahu/unitree_go1_ros/actions/workflows/docs.yml/badge.svg?branch=main)](https://sattwik-sahu.github.io/unitree_go1_ros/)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Isaac ROS Lyrical](https://img.shields.io/badge/policy-ROS_2_Lyrical-76B900?logo=nvidia)](isaac-deploy.md)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)](compatibility.md)
[![Docker](https://img.shields.io/badge/runs_in-Docker-2496ED?logo=docker&logoColor=white)](https://github.com/sattwik-sahu/unitree_go1_ros/blob/main/compose.yaml)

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

!!! tip "No robot, or a new policy? Test in simulation first"
    A simulated Go1 in Isaac Sim answers like the real one: the same driver, controllers and
    policy run on it unchanged. See [Test in simulation](simulation.md).

## Packages

| Package | Contents |
|---|---|
| `go1_driver` | high-level node, low-level ros2_control hardware plugin |
| `go1_description` | URDF/xacro + meshes (one model for both modes) |
| `go1_bringup` | launch files, `stand` command |
| `go1_isaac_deploy` | run Isaac Lab / Isaac Sim policies with Isaac ROS Deploy ([Isaac ROS Deploy guide](isaac-deploy.md)) |
| `go1_cameras` | the robot's built-in cameras as images, and their setup screen |
| `go1_tools` | keyboard teleop, Foxglove bridge (dev only) |
