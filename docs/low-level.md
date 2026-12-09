# Low-level control

Joint-level control with **ros2_control** at 500 Hz. You command every motor; nothing keeps the robot upright for you.

!!! danger "Read this first"
    - **Hang the robot up** (or let it lie down) for your first runs.
    - Keep the **remote in hand**. Unitree's power limit (`PowerProtect`) is on at level 1 (10 %).
    - Untested on hardware so far. Treat every first run as an experiment.

## 1. Put the robot in low-level mode

With the robot lying down, on the Unitree remote (see Unitree's manual for your firmware):

<kbd>L2</kbd> + <kbd>A</kbd> → <kbd>L2</kbd> + <kbd>B</kbd> → <kbd>L1</kbd> + <kbd>L2</kbd> + <kbd>START</kbd>

## 2. Run

=== "Docker (robot)"

    ```bash
    docker compose -f docker/compose.go1.yaml --profile low up
    ```

=== "Devcontainer"

    ```bash
    ros2 launch go1_bringup go1_low.launch.py \
      params_file:=/ros2_ws/config/params.low.yaml
    ```

=== "No robot (mock)"

    ```bash
    ros2 launch go1_bringup go1_low.launch.py \
      params_file:=/ros2_ws/config/params.low.yaml use_mock_hardware:=true
    ```

All joints start in **damping** (soft, no stiffness).

## 3. Stand up / lie down

```bash
ros2 run go1_bringup stand up     # rise in 3 s
ros2 run go1_bringup stand down   # lie down, then back to damping
ros2 run go1_bringup stand damp   # release every controller: go soft now
```

## Hardware interfaces

Each motor runs `tau = kp·(q* − q) + kd·(dq* − dq) + tau_ff`.

| Per joint | Interfaces |
|---|---|
| command | `position` (q\*), `velocity` (dq\*), `effort` (tau_ff), `kp`, `kd` |
| state | `position`, `velocity`, `effort` |

Sensors: `imu_sensor` (orientation, angular velocity, acceleration) and `FR_foot` … `RL_foot` (`force.z`, raw).

**Unclaimed commands fall back to safe defaults:**

| You claim | The motor gets |
|---|---|
| nothing | damping: `kp = 0`, `kd = 1.0` |
| `position` only | `kp = 80`, `kd = 3` |
| `kp` / `kd` too | your gains |

When a controller stops, its commands are cleared: those joints fall back to damping.

!!! tip "Pure torque control"
    Claim `effort` **and** `kd` and command `kd = 0`, otherwise damping is added on top of your torque.

## Send commands

Only standard ROS 2 messages: no Unitree types. Every controller starts **inactive**; activate the ones you need.

| Controller | Topic (in `/go1`) | Message |
|---|---|---|
| `position_controller` | `position_controller/commands` | `std_msgs/Float64MultiArray` (12 rad) |
| `velocity_controller` | `velocity_controller/commands` | `std_msgs/Float64MultiArray` (12 rad/s) |
| `effort_controller` | `effort_controller/commands` | `std_msgs/Float64MultiArray` (12 N·m) |
| `kp_controller` | `kp_controller/commands` | `std_msgs/Float64MultiArray` (12 gains) |
| `kd_controller` | `kd_controller/commands` | `std_msgs/Float64MultiArray` (12 gains) |
| `stand_controller` | `stand_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` |

Value order: `FR_hip, FR_thigh, FR_calf, FL_hip, FL_thigh, FL_calf, RR_hip, RR_thigh, RR_calf, RL_hip, RL_thigh, RL_calf`.

Each controller claims a different interface, so you can **combine** them:

=== "Position (default gains)"

    ```bash
    ros2 control switch_controllers -c /go1/controller_manager --activate position_controller
    ros2 topic pub -r 50 /go1/position_controller/commands std_msgs/msg/Float64MultiArray \
      "{data: [0.0, 0.9, -1.8, 0.0, 0.9, -1.8, 0.0, 0.9, -1.8, 0.0, 0.9, -1.8]}"
    ```

=== "Position + your gains"

    ```bash
    ros2 control switch_controllers -c /go1/controller_manager \
      --activate position_controller kp_controller kd_controller
    ros2 topic pub --once /go1/kp_controller/commands std_msgs/msg/Float64MultiArray \
      "{data: [40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]}"
    ros2 topic pub --once /go1/kd_controller/commands std_msgs/msg/Float64MultiArray \
      "{data: [2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0]}"
    # then stream position targets as above
    ```

=== "Torque"

    ```bash
    ros2 control switch_controllers -c /go1/controller_manager \
      --activate effort_controller kd_controller
    ros2 topic pub --once /go1/kd_controller/commands std_msgs/msg/Float64MultiArray \
      "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
    ros2 topic pub -r 500 /go1/effort_controller/commands std_msgs/msg/Float64MultiArray \
      "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
    ```

=== "Python"

    ```python
    import rclpy
    from std_msgs.msg import Float64MultiArray

    rclpy.init()
    node = rclpy.create_node("my_gait")
    pub = node.create_publisher(Float64MultiArray, "/go1/position_controller/commands", 10)
    stand = [0.0, 0.9, -1.8] * 4
    node.create_timer(0.002, lambda: pub.publish(Float64MultiArray(data=stand)))  # 500 Hz
    rclpy.spin(node)
    ```

!!! danger "No smoothing"
    `position_controller` jumps straight to the target. Start from the current pose
    (read `/go1/joint_states`), or use `stand up` first and move from there.

!!! note "One owner per interface"
    `stand_controller` and `position_controller` both claim `position`. Switch in one call:
    `--deactivate stand_controller --activate position_controller`.
    Deactivating a controller clears its commands: those joints go back to damping.

Your own controller (C++ or a standard one)? Add it to `config/params.low.yaml`; it gets the same interfaces.

## Safety behaviour

| Event | Result |
|---|---|
| No robot at start | hardware refuses to activate, launch stops with an error |
| No state for 0.1 s | all joints → damping (latched) |
| `PowerProtect` trips | all joints → damping (latched) |
| Shutdown (Ctrl-C) | damping before exit |

Recover from a latch:

```bash
ros2 control set_hardware_component_state -c /go1/controller_manager Go1System inactive
ros2 control set_hardware_component_state -c /go1/controller_manager Go1System active
```

Gains, limits and the robot IP live in `src/go1_description/xacro/ros2_control.xacro`.
