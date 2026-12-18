# High-level control

Send body velocities; Unitree's onboard controller walks and balances.

![driving the mock high-level driver with cmd_vel](assets/demos/high_level.gif)

*Mock driver (`use_mock_hardware:=true`) shown in RViz: `cmd_vel` moves the
odometry, and the robot stops when `cmd_vel` goes quiet. The mock integrates the command; the real
robot walks.*

<video src="assets/demos/high_level_real.mp4" controls muted loop playsinline width="320"></video>

*Real Go1 driven with `cmd_vel` from the laptop: it walks forward, turns and walks back. Foxglove on
the laptop draws `base_link` moving against `odom` as the robot walks. The orange strap is a safety line.*

## Run

=== "Docker (robot)"

    ```bash
    docker compose --profile high up
    ```

=== "Devcontainer"

    ```bash
    ros2 launch go1_bringup go1_high.launch.py \
      params_file:=/ros2_ws/config/params.high.yaml
    ```

=== "No robot (mock)"

    ```bash
    ros2 launch go1_bringup go1_high.launch.py \
      params_file:=/ros2_ws/config/params.high.yaml use_mock_hardware:=true
    ```

    A stand-in driver with the same topics and parameters: it integrates `cmd_vel` into `odom`
    and TF, and the legs stay in the standing pose.

Drive it:

```bash
ros2 run go1_tools keyboard_teleop
```

!!! danger "Before the first drive"
    Robot standing, space around it, **Unitree remote in hand**. Lower `max_vx` / `max_wz` in
    `config/params.high.yaml` first. Release the keys: the robot must stop within ~0.25 s.

## Topics (namespace `/go1`)

| Topic | Type | |
|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | in |
| `odom` | `nav_msgs/Odometry` | out, + TF `odom → base_link` |
| `imu` | `sensor_msgs/Imu` | out |
| `joint_states` | `sensor_msgs/JointState` | out |
| `battery` | `sensor_msgs/BatteryState` | out |

## Parameters

`config/params.high.yaml` (mounted into the container, no rebuild needed):

| Parameter | Default | |
|---|---|---|
| `max_vx`, `max_vy`, `max_wz` | 0.4, 0.2, 1.0 | velocity limits (m/s, rad/s) |
| `cmd_vel_timeout` | 0.25 | stop if `cmd_vel` goes quiet (s) |
| `publish_tf` | true | set false when an EKF owns `odom → base_link` |
| `robot_ip` | `192.168.123.161` | Ethernet. Wi-Fi hotspot: `192.168.12.1` |
| `robot_port`, `local_port` | 8082, 8090 | UDP ports (Unitree defaults) |

!!! note "Floats need a decimal point"
    Write `1.0`, not `1`, or the node refuses to start (`InvalidParameterTypeException`).
