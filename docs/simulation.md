# Test in simulation

Try high-level, low-level or a policy on a **simulated Go1 in Isaac Sim** before the real robot.
The robot's driver, controllers and Isaac ROS Deploy run **unchanged**. The simulator answers on
the Go1's UDP ports, so it stands in for the robot, and only the robot's IP address changes.

<video src="../assets/demos/sim_policy.mp4" controls muted loop playsinline width="540"></video>

*An Isaac Lab policy (`ros2_control` runtime) driven by `cmd_vel` in the simulator: forward, turn,
sideways, turn in place, backward, stop.*

```text
           your stack (unchanged)                        robot side
 ┌──────────────────────────────────────┐     UDP     ┌──────────────────────────┐
 │ go1_high / go1_low / go1_policy       │ ◀────────▶ │ real Go1   192.168.123.x  │
 │ (driver, ros2_control, Isaac Deploy)  │            │   ─ or ─                  │
 └──────────────────────────────────────┘            │ go1_sim    127.0.0.1      │
                                                      └──────────────────────────┘
```

## Requirements

- Linux with an **NVIDIA RTX GPU** and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), as for the [policy](isaac-deploy.md#requirements).
- **~25 GB of disk** for the simulator image. It is built on NVIDIA's Isaac Sim 6.2 image
  (an 11 GB download):

```bash
docker compose --profile sim build
```

## Run

Start the simulator together with the stack you want to test. `GO1_ROBOT_IP=127.0.0.1` points
the driver at the simulator:

=== "Policy"

    ```bash
    export GO1_ROBOT_IP=127.0.0.1
    LEAPP_POLICY_PATH=./config/policies/my_policy \
      docker compose --profile sim --profile policy up
    ```

    The robot stands up and hands over to the policy, exactly as described in the
    [Isaac ROS Deploy guide](isaac-deploy.md#3-deploy). Then drive it:

    ```bash
    ros2 run go1_tools keyboard_teleop    # or publish /go1/cmd_vel
    ```

=== "Low-level"

    ```bash
    export GO1_ROBOT_IP=127.0.0.1
    docker compose --profile sim --profile low up
    ros2 run go1_bringup stand up         # in another terminal
    ```

=== "High-level"

    ```bash
    export GO1_ROBOT_IP=127.0.0.1
    docker compose --profile sim --profile high up
    ros2 run go1_tools keyboard_teleop    # in another terminal
    ```

The driver waits until the simulator reports ready. The first start takes **~2.5 min**, because
Isaac Sim compiles its shaders. Later starts take **~25 s** (they are cached in a Docker volume).
Stop everything with Ctrl-C or `docker compose --profile sim down`.

!!! tip "Watching it live"
    Open [Foxglove](tools.md) as with the real robot: the same `joint_states`, IMU, `odom` and
    robot model come out of the driver.

## Move to the real robot

When the policy behaves in simulation, deploy the **same files with the same command**, minus
the simulator:

```bash
unset GO1_ROBOT_IP                         # back to robot_ip in the params file
LEAPP_POLICY_PATH=./config/policies/my_policy \
  docker compose --profile policy up       # no --profile sim
```

| | Simulation | Real robot |
|---|---|---|
| Policy folder, `params.*.yaml` | same | same |
| Images (`go1_control:deploy`, `go1_control:isaac`) | same | same |
| `GO1_ROBOT_IP` | `127.0.0.1` | unset (`192.168.123.10`, from the params file) |
| `--profile sim` | yes | no |
| Robot setup | none | Ethernet, low-level mode on the remote ([Low-level control](low-level.md)) |

!!! danger "Simulation is not a safety certificate"
    A policy that walks here can still fail on the robot. Follow the
    [hanging-harness steps](isaac-deploy.md) for every new policy.

## What is simulated

| Part | In the simulator | Same as |
|---|---|---|
| Motors | `τ = τ_ff + kp (q* − q) + kd (q̇* − q̇)` at 500 Hz, clipped to 23.7 / 23.7 / 35.55 Nm and the torque-speed curve; armature 0.01 kg m², friction 0.1 Nm | Isaac Lab's Go1 `DCMotor` used for training |
| Model | the URDF from `go1_description`, built from the same xacro as the driver | the driver |
| Physics | Newton (MuJoCo Warp), 500 Hz, flat ground | Isaac Lab training (Newton) |
| IMU | quaternion, gyro, accelerometer (with gravity) of the trunk | real IMU, without noise |
| Low-level wire format | Unitree's `LowCmd` / `LowState`, checked byte for byte against the SDK | the robot |
| Safety | the SDK's real `PowerProtect` runs in the driver | the robot |
| **High-level** | a **kinematic stand-in**: the trunk follows `cmd_vel` with a 0.25 s lag and the legs play a trot animation | **not** Unitree's walking controller: use it to test your nodes, not the gait |

Not simulated: foot contact sensors (read 0), battery (always full), terrain, sensor noise and
motor latency. A policy that relies on them, or is brittle without randomization, may still
behave differently on the robot.

## Record a video

Pass options to the simulator with `GO1_SIM_ARGS`. `--record` saves the motion when the
simulator stops, then `render` films it into `GO1_SIM_OUTPUT` (default `./sim_output`):

```bash
mkdir -p sim_output && chmod 777 sim_output       # the simulator runs as user 1234
GO1_SIM_ARGS="--record /output/run.npz" docker compose --profile sim --profile policy up
# ... drive it, then Ctrl-C
docker compose --profile sim run --rm go1_sim render /output/run.npz --out /output/run.mp4
```

Rendering is slower than real time (about 3 s per second of motion on an RTX A4500).
`--captions FILE` overlays text: one `<unix time> <caption>` per line.

## Options

| `GO1_SIM_ARGS` | Default | |
|---|---|---|
| `--record FILE` | off | save the motion (`.npz`) for `render` |
| `--duration S` | run until stopped | stop after S seconds |
| `--engine newton\|physx` | `newton` | physics engine |
| `--physics-hz HZ` | `500` | physics and motor rate |
| `--armature`, `--friction` | `0.01`, `0.1` | joint rotor inertia (kg m²) and friction (Nm) |

The simulator logs its health every 10 s:

```text
[go1_sim] INFO t=  50s level=low  steps=25000 late=0 step=1.25ms p99=1.58ms cmds low=24618 ...
```

`late` counts steps that fell behind real time. If it keeps growing, close other GPU programs.

## Numbers

Measured on a Ryzen workstation with an RTX A4500:

| | |
|---|---|
| Simulator image | 21 GB (11 GB download) |
| Start, first time / cached | ~145 s / ~25 s |
| Physics step (500 Hz budget: 2 ms) | 1.25 ms mean, 1.6 ms p99, 0 late steps |
| Policy (`ros2_control`) on the simulator | 50 Hz, stands up, walks at the commanded velocity |
