# Controllers

Low-level only. Every controller is loaded **inactive**: joints stay soft (damping) until you activate one.
Standard ROS 2 messages only, no Unitree types.

## Basics

```bash
CM="-c /go1/controller_manager"
ros2 control list_controllers $CM                       # what is active
ros2 control switch_controllers $CM --activate position_controller
ros2 control switch_controllers $CM --deactivate position_controller   # -> damping
ros2 control switch_controllers $CM --deactivate stand_controller --activate position_controller  # swap
```

## Which one?

| Controller | You send | Use for |
|---|---|---|
| `stand_controller` | smooth trajectories | standing up, scripted poses (`stand up`) |
| `position_controller` | target angles (rad) | gaits, IK, most RL policies |
| `velocity_controller` | target joint speeds (rad/s) | velocity-level control |
| `effort_controller` | torques (N·m) | MPC, whole-body control |
| `kp_controller` / `kd_controller` | stiffness / damping gains | tune or override the default gains |

## Topics

| Controller | Topic (in `/go1`) | Message |
|---|---|---|
| `position_controller` | `position_controller/commands` | `std_msgs/Float64MultiArray` (12 rad) |
| `velocity_controller` | `velocity_controller/commands` | `std_msgs/Float64MultiArray` (12 rad/s) |
| `effort_controller` | `effort_controller/commands` | `std_msgs/Float64MultiArray` (12 N·m) |
| `kp_controller` | `kp_controller/commands` | `std_msgs/Float64MultiArray` (12 gains) |
| `kd_controller` | `kd_controller/commands` | `std_msgs/Float64MultiArray` (12 gains) |
| `stand_controller` | `stand_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` |

Value order: `FR_hip, FR_thigh, FR_calf, FL_hip, FL_thigh, FL_calf, RR_hip, RR_thigh, RR_calf, RL_hip, RL_thigh, RL_calf`.

## Examples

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

=== "Velocity"

    ```bash
    ros2 control switch_controllers -c /go1/controller_manager --activate velocity_controller
    ros2 topic pub -r 50 /go1/velocity_controller/commands std_msgs/msg/Float64MultiArray \
      "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
    ```
    Velocity alone uses `kd = 3`, `kp = 0`: the joint tracks speed, not position.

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
