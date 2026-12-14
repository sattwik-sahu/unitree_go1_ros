# Sensors

What the robot reports, and where to find it (namespace `/go1`).

| Sensor | What it is | High-level topic | Low-level topic |
|---|---|---|---|
| **Joint encoders** | angle, speed and estimated torque of all 12 motors | `joint_states` | `joint_states` |
| **IMU** | gyro + accelerometer in the body. The robot fuses them into an orientation (roll/pitch/yaw). | `imu` | `imu_sensor_broadcaster/imu` |
| **Foot sensors** | pressure pad in each foot: tells you if a foot touches the ground. Raw units, not newtons. | – | `dynamic_joint_states` (`FR_foot` … `RL_foot`, `force.z`) |
| **Odometry** | robot's own position/velocity estimate. Drifts over time. | `odom` + TF `odom → base_link` | – |
| **Battery** | charge, voltage, current, cell voltages | `battery` | – |

## IMU in short

An **I**nertial **M**easurement **U**nit measures how the body rotates and accelerates:

| Field | Unit | Meaning |
|---|---|---|
| `orientation` | quaternion | which way the body is tilted/facing. Yaw drifts slowly. |
| `angular_velocity` | rad/s | how fast it rotates (gyro) |
| `linear_acceleration` | m/s² | acceleration **including gravity**: ~9.81 on `z` when standing still |

Use it for balance (low-level) or to fuse with odometry in an EKF (high-level: set `publish_tf: false`).

```bash
ros2 topic echo /go1/imu --once        # high-level
ros2 topic echo /go1/imu_sensor_broadcaster/imu --once   # low-level
```

## Not exposed

The Go1's cameras, ultrasound sensors and onboard Jetsons/Pi run their own software and are not part of this driver.
