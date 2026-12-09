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
ros2 run go1_bringup stand damp   # go soft immediately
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

## Controllers

| Controller | State at start |
|---|---|
| `joint_state_broadcaster` → `/go1/joint_states` | active |
| `imu_sensor_broadcaster` → `/go1/imu_sensor_broadcaster/imu` | active |
| `stand_controller` (joint trajectory, position) | inactive |

Add your own in `config/params.low.yaml`, then:

```bash
ros2 control switch_controllers -c /go1/controller_manager \
  --deactivate stand_controller --activate my_controller
```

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
