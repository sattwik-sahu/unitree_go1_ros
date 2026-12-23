# Unitree Go1 ROS 2

[![CI](https://github.com/sattwik-sahu/unitree_go1_ros/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/sattwik-sahu/unitree_go1_ros/actions/workflows/ci.yml)
[![Docs](https://github.com/sattwik-sahu/unitree_go1_ros/actions/workflows/docs.yml/badge.svg?branch=main)](https://sattwik-sahu.github.io/unitree_go1_ros/)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Isaac ROS Lyrical](https://img.shields.io/badge/policy-ROS_2_Lyrical-76B900?logo=nvidia)](https://sattwik-sahu.github.io/unitree_go1_ros/isaac-deploy/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)](https://sattwik-sahu.github.io/unitree_go1_ros/compatibility/)
[![Docker](https://img.shields.io/badge/runs_in-Docker-2496ED?logo=docker&logoColor=white)](compose.yaml)

ROS 2 **Jazzy** driver for the Unitree Go1, in Docker, with **high-level** (`cmd_vel`) and **low-level** (ros2_control, per-joint) control.

📖 **Docs: <https://sattwik-sahu.github.io/unitree_go1_ros/>** · [Compatibility](https://sattwik-sahu.github.io/unitree_go1_ros/compatibility/)

## Quick start

```bash
git clone --recursive https://github.com/sattwik-sahu/unitree_go1_ros.git
cd unitree_go1_ros && git lfs pull

cp .env.example .env   # optional: domain ID, middleware

# high-level: walk with cmd_vel
docker compose --profile high up

# low-level: joint control via ros2_control (joints start in damping)
docker compose --profile low up
```

Built-in cameras (off by default, see [Cameras](https://sattwik-sahu.github.io/unitree_go1_ros/cameras/)):

```bash
docker compose run --rm camera_setup                   # once per robot
GO1_CAMERAS=face,chin docker compose --profile low up
```

From the devcontainer (`devpod up . --ide openvscode`):

```bash
ros2 run go1_tools keyboard_teleop   # high-level: drive
ros2 run go1_bringup stand up        # low-level: stand / down / damp
```

No robot? Add `GO1_MOCK_HARDWARE=true` to any profile:

```bash
GO1_MOCK_HARDWARE=true docker compose --profile low up
```

| High level (`cmd_vel`) | Low level (`stand up` / `stand down`) |
|---|---|
| ![high level](docs/assets/demos/high_level.gif) | ![low level](docs/assets/demos/low_level.gif) |

> [!WARNING]
> Low-level control means **you** keep the robot upright. Hang it up for first runs and keep the remote in hand.

## Topics

All topics are under the `/go1` namespace. Every message type is a standard ROS 2 type; there are no Unitree messages.

### Both modes

| Topic | Type | What it does |
|---|---|---|
| `joint_states` | `sensor_msgs/JointState` | 12 joint angles, velocities, torques |
| `robot_description` | `std_msgs/String` | URDF of the Go1 |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | every link's pose, from `robot_state_publisher` |

### High-level (`--profile high`)

| Topic | Type | Dir | What it does |
|---|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | in | walk: `linear.x/y` m/s, `angular.z` rad/s. Stops if silent for 0.25 s |
| `odom` | `nav_msgs/Odometry` | out | robot's own odometry (drifts) + TF `odom → base_link` |
| `imu` | `sensor_msgs/Imu` | out | orientation, angular velocity, acceleration |
| `battery` | `sensor_msgs/BatteryState` | out | charge, voltage, current, cell voltages |

### Low-level (`--profile low`)

Commands go through standard [ros2_controllers](https://control.ros.org/jazzy/doc/ros2_controllers/doc/controllers_index.html). Every controller below starts **inactive**, so the joints are in damping until you activate one.

| Topic | Type | Dir | What it does |
|---|---|---|---|
| `position_controller/commands` | `std_msgs/Float64MultiArray` | in | 12 target angles (rad) |
| `velocity_controller/commands` | `std_msgs/Float64MultiArray` | in | 12 target velocities (rad/s) |
| `effort_controller/commands` | `std_msgs/Float64MultiArray` | in | 12 feed-forward torques (N·m) |
| `kp_controller/commands` | `std_msgs/Float64MultiArray` | in | 12 stiffness gains |
| `kd_controller/commands` | `std_msgs/Float64MultiArray` | in | 12 damping gains |
| `stand_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | in | smooth, time-parameterised moves |
| `stand_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | action | same, with feedback (used by `stand`) |
| `imu_sensor_broadcaster/imu` | `sensor_msgs/Imu` | out | IMU |
| `dynamic_joint_states` | `control_msgs/DynamicJointState` | out | every joint interface |

Each motor computes `tau = kp·(q* − q) + kd·(dq* − dq) + tau_ff`. The 12 values are always in this order:
`FR_hip, FR_thigh, FR_calf, FL_hip, FL_thigh, FL_calf, RR_hip, RR_thigh, RR_calf, RL_hip, RL_thigh, RL_calf`.

```bash
# PD position control: activate, then stream targets
ros2 control switch_controllers -c /go1/controller_manager --activate position_controller
ros2 topic pub --once /go1/position_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.9, -1.8, 0.0, 0.9, -1.8, 0.0, 0.9, -1.8, 0.0, 0.9, -1.8]}"
```

See [Controllers](https://sattwik-sahu.github.io/unitree_go1_ros/controllers/) for velocity/torque control and custom gains, and [Sensors](https://sattwik-sahu.github.io/unitree_go1_ros/sensors/) for what IMU, foot sensors etc. report.

## Isaac Lab / Isaac Sim policies

Deploy a policy exported with [LEAPP](https://nvidia-isaac.github.io/leapp/) through [Isaac ROS Deploy](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_deploy/index.html), either as a ros2_control controller (default) or as ROS 2 nodes (`GO1_POLICY_RUNTIME=nodes`). It needs an NVIDIA GPU (Ampere+) and runs on ROS 2 Lyrical in its own image.

```bash
# robot lying damped, in low-level mode (L1+L2+START). FIRST RUNS: robot in a harness!
LEAPP_POLICY_PATH=./config/policies/<leapp_export> docker compose --profile policy up
# -> stands up, waits 5 s, policy takes over: drive with /go1/cmd_vel
```

`config/policies/` is git-ignored. See the [Isaac ROS Deploy guide](https://sattwik-sahu.github.io/unitree_go1_ros/isaac-deploy/).

## Test in simulation first

A simulated Go1 in **Isaac Sim** answers on the robot's UDP ports, so high-level, low-level and
policies run on it **unchanged**. Only the robot IP changes:

```bash
GO1_ROBOT_IP=127.0.0.1 LEAPP_POLICY_PATH=./config/policies/<leapp_export> \
  docker compose --profile sim --profile policy up     # or --profile low / high
```

Happy with it? Drop `GO1_ROBOT_IP` and `--profile sim`: the same command runs the real robot.
See [Test in simulation](https://sattwik-sahu.github.io/unitree_go1_ros/simulation/).

## Images

| Image | Profiles | Size | Start (to ready) |
|---|---|---|---|
| `go1_control:deploy` | `high`, `low` | 1.05 GB | ~2 s |
| `go1_control:isaac` | `policy` | 19.7 GB | ~20 s to policy active (+ engine build on first run) |
| `go1_sim:latest` | `sim` | 21 GB | ~25 s (first start ~145 s) |

## Configuration

| What | Where |
|---|---|
| Robot IP, ports, limits | `config/params.high.yaml`, `config/params.low.yaml` (IP also `GO1_ROBOT_IP`) |
| Isaac policy controllers (rate, gains, safety) | `config/params.policy.yaml` ([guide](docs/policy-params.md)) |
| Built-in cameras | `GO1_CAMERAS` in `.env`, `config/params.cameras.yaml` |
| Domain ID, middleware (Fast DDS / Cyclone / Zenoh) | `.env` (see `.env.example`) |

## Packages

| Package | Contents |
|---|---|
| `go1_driver` | high-level node, low-level ros2_control hardware plugin |
| `go1_description` | URDF/xacro + meshes (shared by both modes) |
| `go1_bringup` | launch files, `stand` command |
| `go1_isaac_deploy` | Isaac Lab / Isaac Sim policies via Isaac ROS Deploy |
| `go1_cameras` | the robot's built-in cameras as images, and their setup screen |
| `go1_tools` | keyboard teleop, Foxglove bridge + layout (dev only) |
| `sim/` (not a ROS package) | simulated Go1 for Isaac Sim, see [Test in simulation](docs/simulation.md) |

## Acknowledgements

- [Unitree legged SDK](https://github.com/unitreerobotics/unitree_legged_sdk) and the Go1 model from [unitree_ros](https://github.com/unitreerobotics/unitree_ros) (BSD-3-Clause)
- [snt-arg/unitree_ros](https://github.com/snt-arg/unitree_ros) as a reference for mapping SDK state to ROS messages
