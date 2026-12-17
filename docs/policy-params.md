# Policy parameters (`params.policy.yaml`)

`config/params.policy.yaml` configures the controllers that run an Isaac Lab / Isaac Sim policy on the Go1.
This page explains every parameter, and which ones you have to change for a new policy.

!!! danger "A wrong value here can throw the robot"
    Gains, the policy rate and the safety limits act directly on the motors. After **any** change to this
    file, test again in the harness first, as in the [Isaac ROS Deploy guide](isaac-deploy.md).

## TL;DR: what to change for a new policy

Open the LEAPP bundle YAML of your export (`<task>.yaml`) and the Isaac Lab task config you trained with.

| Change | Key | Set it to | Where to find the value |
|---|---|---|---|
| **Always check** | `inference_controller.decimation` | `500 / frequency` | bundle YAML: `pipeline.configs.frequency` (50 Hz → `10`) |
| **Always check** | `safety_controller.kp` / `kd`, `default_kp` / `default_kd` | the training actuator stiffness / damping | task config: `actuators` (`stiffness`, `damping`). The bundle's `kind: kp` / `kd` outputs, if any, override these |
| **Always check** | `policy_command_controller.kp` / `kd` | same as above | (only used by `runtime=nodes`) |
| If the policy reads other topics | `inference_controller.topic_input_sources`, `source_to_topic` | one entry per topic input | bundle YAML: the inputs' `kind:` |
| Usually keep | `safety_controller.out_of_domain_detection.velocity_threshold` | joint speeds that should never happen | your policy's normal top joint speed, with margin |
| Usually keep | `safety_controller.max_blend_ratio_speed` | how fast the policy takes over (per s) | — |
| Never | controller `type`s, `command_prefix` / `command_suffix`, `joints`, `hardware_command_interfaces`, `enforce_command_limits` | — | these wire the chain to the Go1 |

The values in the repo match the Go1Offroad exports: 50 Hz, kp 25, kd 0.5.

## Using a file per policy

The file is mounted into the container, so edits need no rebuild. To keep settings with an export, copy the
file into the export folder and point `GO1_POLICY_PARAMS` at it:

```bash
cp config/params.policy.yaml config/policies/my_policy/params.policy.yaml
# edit it, then
LEAPP_POLICY_PATH=./config/policies/my_policy \
GO1_POLICY_PARAMS=./config/policies/my_policy/params.policy.yaml \
docker compose --profile policy up
```

This is safe: the launch file only takes YAMLs with top-level `models` and `pipeline` as the bundle, so it
ignores the params file next to it. `config/policies/` is git-ignored, so the copy stays local.

## How the file is used

The launch file (`go1_isaac_deploy/go1_policy.launch.py`) does this at start:

1. It loads `params.low.yaml` (the low-level driver, `stand_controller`, broadcasters, `update_rate: 500`).
2. It merges `params.policy.yaml` on top. Nodes are matched by name, and nested keys are merged, so a key
   here **overrides** the same key in `params.low.yaml` and everything else is kept.
3. It sets `inference_controller.config_path` to the bundle it found in `LEAPP_POLICY_PATH`.
4. It writes the result to `/tmp/go1_policy_params_*.yaml` and starts low-level control with it.

So write only what you need to change. `/**/` in front of a node name means "in any namespace" (default
`go1`). Don't use YAML anchors (`&joints` / `*joints`): the merge does not keep them, so the file lists the
joints in full.

The controllers are chained like this:

```
ros2_control runtime:  inference_controller ─────────────────────────────────────┐
nodes runtime:         policy nodes ─ JointCommand ─ policy_command_controller ──┤
                                                                                 ▼
                     safety_controller/<joint>/{position,kp,kd}_raw
                                                                                 │
                               safety_controller (blend + speed check) ─▶ Go1 motors
                                     │ trips
                                     ▼
                               freeze_controller
```

The policy never writes to the motors itself. It writes to `safety_controller`'s input ("reference")
interfaces, and `safety_controller` decides what the motors get.

---

## `controller_manager`

```yaml
/**/controller_manager:
  ros__parameters:
    enforce_command_limits: false
    inference_controller:
      type: isaac_ros_deploy_ros2_control/InferenceController
    ...
```

| Key | Default here | What it does | Change? |
|---|---|---|---|
| `enforce_command_limits` | `false` | Lyrical's default `true` deactivates the whole chain (legs go to damping) when a command goes more than 0.5° past a URDF joint limit. NVIDIA turns it off and lets `safety_controller` deal with bad commands. | No |
| `<name>.type` | the Isaac ROS Deploy plugins | Registers the five controllers under the names the rest of the file and the `policy` script use. | No |

`update_rate` (500 Hz) comes from `params.low.yaml`. Don't change it: the Go1 low-level loop runs at 500 Hz.

| Controller | Plugin | Job |
|---|---|---|
| `inference_controller` | `InferenceController` | Runs the policy inside the control loop (`runtime=ros2_control`) |
| `policy_command_controller` | `ForwardJointCommandController` | Forwards the policy nodes' `JointCommand` (`runtime=nodes`) |
| `safety_controller` | `SafetyController` | Blends the policy in and out, checks joint speeds, writes the motors |
| `freeze_controller` | `FreezeController` | Emergency hold: stiffens the joints where they are |
| `joint_command_broadcaster` | `JointCommandBroadcaster` | Publishes what the policy asked for |

Only one of the first two runs, depending on `GO1_POLICY_RUNTIME`.

---

## `inference_controller` (runtime `ros2_control`)

```yaml
/**/inference_controller:
  ros__parameters:
    config_path: ""
    decimation: 10
    command_prefix: safety_controller
    command_suffix: _raw
    topic_input_sources: ["command/body/velocity"]
    source_to_topic:
      command/body/velocity: policy/cmd_vel   # cmd_vel, zeroed by cmd_vel_guard when silent
    publish_debug_topics: false
```

### `config_path`

The bundle YAML. **Leave it empty**: the launch file fills it in from `LEAPP_POLICY_PATH`. The ONNX files and
`*_initial_values.safetensors` are found relative to it.

### `decimation` ⚠️ change for every policy

The policy runs once every `decimation` control cycles, so its rate is `500 / decimation` Hz. It **must** match
the rate the policy was trained at, or it acts too fast or too slow and the gait breaks.

```
decimation = 500 / pipeline.configs.frequency          # from the bundle YAML
           = 500 * sim.dt * decimation_of_your_task    # from the Isaac Lab task
```

| Training rate | `decimation` |
|---|---|
| 50 Hz (`sim.dt` 0.005 × decimation 4, the Isaac Lab locomotion default) | `10` |
| 100 Hz | `5` |
| 25 Hz | `20` |

The rate must divide 500 Hz exactly.

### `command_prefix`, `command_suffix`

The policy's joint targets are written to `<prefix>/<joint>/<interface><suffix>`, which is
`safety_controller/FR_hip_joint/position_raw`. That is what puts `safety_controller` between the policy and the
motors. **Don't change these.** With an empty prefix, the policy would drive the motors with no safety check.

### `topic_input_sources`, `source_to_topic`

Most inputs come straight from the hardware's state interfaces, with no topics:

| Input `kind` | Read from |
|---|---|
| `state/joint/position`, `state/joint/velocity` | the motors' `position` / `velocity` state interfaces |
| `state/body/rotation`, `state/body/angular_velocity` | the `imu` sensor's state interfaces |

Every **other** input `kind` the bundle has must come from a topic. List each kind in `topic_input_sources`
and map it to a topic in `source_to_topic`. Topic names are relative to the namespace, so `cmd_vel` means
`/go1/cmd_vel`.

| Input `kind` | Message type | Example topic |
|---|---|---|
| `command/body/velocity` | `geometry_msgs/Twist` | `cmd_vel` |
| `state/body/linear_velocity` | `nav_msgs/Odometry` | an estimator's `odom` (the Go1 has none in low-level mode) |

To add one:

```yaml
    topic_input_sources: ["command/body/velocity", "state/body/linear_velocity"]
    source_to_topic:
      command/body/velocity: cmd_vel
      state/body/linear_velocity: odom
```

If a policy needs an input that is in neither table, the controller fails to configure and step `[1/5]` of
the startup reports it.

### `publish_debug_topics`

`true` publishes the observation going into the policy (`~/debug_observation`) and its raw output
(`~/debug_action`). Use it to compare against the same values in simulation. It costs a little time in the
control loop, so leave it `false` otherwise.

---

## `policy_command_controller` (runtime `nodes`)

```yaml
/**/policy_command_controller:
  ros__parameters:
    joint_command_topic: policy/joint_commands
    command_prefix: safety_controller
    command_suffix: _raw
    kp: {".*": 25.0}
    kd: {".*": 0.5}
    joints: [FR_hip_joint, ...]
```

| Key | What it does | Change? |
|---|---|---|
| `joint_command_topic` | Topic the policy nodes publish `isaac_ros_deploy_interfaces/JointCommand` on. The launch file runs them in `<ns>/policy`, so it is `/go1/policy/joint_commands`. | No |
| `command_prefix`, `command_suffix` | As for `inference_controller`. | No |
| `kp`, `kd` | Gains used when a `JointCommand` has no gains. Keys are regexes matched against joint names. | **Yes**, like `safety_controller.kp` / `kd` |
| `joints` | The 12 Go1 joints. | No |

With `runtime=nodes` the policy's topic inputs are not set here. They come from the launch argument
`source_to_topic` (`source:topic,...`). Its default maps joint states, the IMU and `cmd_vel`; pass your own
with `ros2 launch go1_isaac_deploy go1_policy.launch.py runtime:=nodes source_to_topic:=...` if the policy
needs other inputs.

---

## `safety_controller`

The most important block. It owns the motors while the policy runs.

```yaml
/**/safety_controller:
  ros__parameters:
    joints: [FR_hip_joint, ...]
    hardware_command_interfaces: [position, kp, kd]
    kp: {".*": 25.0}
    kd: {".*": 0.5}
    default_kp: 25.0
    default_kd: 0.5
    blend_strategy: interpolate
    blend_ratio: 0.0
    max_blend_ratio_speed: 1.0
    out_of_domain_detection: {...}
```

### `joints`, `hardware_command_interfaces`

The 12 Go1 joints, and the motor interfaces `safety_controller` writes. The Go1 motor takes a target
position, kp and kd, and computes `tau = kp·(q* − q) + kd·(0 − dq)`. Velocity and effort stay unclaimed, so
the driver sends `dq* = 0` and no feed-forward torque, as in Isaac Lab's implicit PD actuator. **Don't
change these.**

### `kp`, `kd`, `default_kp`, `default_kd` ⚠️ change for every policy

The PD gains sent with the policy's position targets. They must equal the **stiffness and damping of the
actuators you trained with**: the policy learned its targets for those gains. With other gains the same
targets give different torques, and the robot is too stiff, too soft, or shakes.

Find them in the task config:

```python
actuators={"base_legs": DCMotorCfg(joint_names_expr=[".*"], stiffness=25.0, damping=0.5, ...)}
```

- `kp` / `kd`: maps from a joint-name regex to a gain. Use `".*"` for one value on all joints, or split it,
  e.g. `".*_hip_joint": 20.0` and `".*_(thigh|calf)_joint": 25.0`.
- `default_kp` / `default_kd`: used for any joint no regex matches. Set them to the same value.

If the bundle has outputs of `kind: kp` / `kd` (the Go1Offroad exports do), the policy's own gains are used
and these are only the fallback. Set them to the same numbers anyway, so the pose `safety_controller` holds
at blend 0 uses them too.

The stand uses stiffer gains (80 / 3.0). When the policy takes over, the joints switch to the policy's
gains, so the body may drop slightly during the hold at blend 0. That is expected.

| Go1 gains for reference | kp | kd |
|---|---|---|
| Isaac Lab Go1 (`UNITREE_GO1_CFG`), Go1Offroad exports | 25 | 0.5 |
| `stand_controller` (URDF `position_kp` / `position_kd` in `ros2_control.xacro`) | 80 | 3.0 |
| `freeze_controller` (below) | 30 | 1.0 |

### `blend_strategy`, `blend_ratio`, `max_blend_ratio_speed`

`safety_controller` mixes two position targets: the pose it was activated in (the stand) and the policy's
target.

```
target = (1 − blend_ratio) · hold_pose + blend_ratio · policy_target
```

| Key | Default | What it does | Change? |
|---|---|---|---|
| `blend_strategy` | `interpolate` | The mixing above. | No |
| `blend_ratio` | `0.0` | 0 = hold the stand, 1 = follow the policy. **Keep it 0 here**: the `policy` script raises it after the hand-over (`policy start --blend 1.0`, `policy blend 0.5`). | No |
| `max_blend_ratio_speed` | `1.0` | Largest change of `blend_ratio` per second, so 0 → 1 takes 1 s. Lower is gentler (0.5 → 2 s). The `policy stop` script waits 1.5 s for the ramp down, so raise its `RAMP_DOWN` if you go below about 0.7. | Maybe |

`default_position` (commented out) makes the hold pose a fixed pose instead of the activation pose:

```yaml
    default_position:
      ".*_hip_joint": 0.0
      ".*_thigh_joint": 0.9
      ".*_calf_joint": -1.8
```

Leave it unset: the robot is already standing in `stand_controller`'s pose when the policy starts, so
holding that pose causes no jump.

### `out_of_domain_detection`

The automatic emergency stop. When the joints move faster than a policy on a working robot ever should, it
switches to `freeze_controller`.

| Key | Default | What it does | Change? |
|---|---|---|---|
| `velocity_threshold.mean_velocity` | `10.0` rad/s | Trips when the mean joint speed over all 12 joints is above it. | Maybe |
| `velocity_threshold.max_velocity` | `25.0` rad/s | Trips when any one joint is faster. The Go1 motors top out near 30 rad/s. | Maybe |
| `emergency_controller` | `freeze_controller` | Controller switched to when it trips. | No |
| `switch_timeout` | `2.0` s | How long the switch may take. | No |
| `deactivate_controllers` | the policy chain | Controllers stopped when it trips (empty list = every controller). | No |

To tune the thresholds, run the policy in the harness with `ros2 topic echo /go1/joint_states` and look at
the joint speeds while it walks at full command. Set the limits clearly above that. Too low and it trips
during normal walking. Too high and it trips only after the robot has already flailed. A fast or jumping
gait may need higher limits. Never set `max_velocity` above 30.

When it trips, the container prints `SAFETY TRIPPED`. See [If something goes wrong](isaac-deploy.md#if-something-goes-wrong).

---

## `freeze_controller`

```yaml
/**/freeze_controller:
  ros__parameters:
    joints: [FR_hip_joint, ...]
    kp: {".*": 30.0}
    kd: {".*": 1.0}
```

Holds every joint where it was when the safety check tripped. Its gains are a little stiffer and much more
damped than the policy's, to stop the motion. If the robot shakes while frozen, lower `kp` or raise `kd`. Stay
at or below `stand_controller`'s 80 / 3.0. `joints` stays as it is.

---

## `joint_command_broadcaster`

```yaml
/**/joint_command_broadcaster:
  ros__parameters:
    topic_name: applied_joint_commands
    command_prefix: safety_controller
    command_suffix: _raw
    joints: [FR_hip_joint, ...]
```

Publishes what the policy asked for (the `_raw` interfaces, before blending) on
`/go1/joint_command_broadcaster/applied_joint_commands`. Compare it with `/go1/joint_states` to see how
well the joints follow. Nothing to change. You may rename `topic_name`.

---

## Not in this file

| Setting | Where |
|---|---|
| Stand pose and gains before the policy takes over | `stand_controller` in `params.low.yaml` |
| Seconds standing before the policy starts | `GO1_STAND_HOLD` (see [Options](isaac-deploy.md#options)) |
| Which policy | `LEAPP_POLICY_PATH` |
| `ros2_control` or `nodes` runtime | `GO1_POLICY_RUNTIME` |
| Which file is used | `GO1_POLICY_PARAMS` |

## Checklist for a new policy

1. `decimation` = `500 / pipeline.configs.frequency`.
2. `safety_controller` `kp`, `kd`, `default_kp`, `default_kd` = the training actuator stiffness and damping
   (and `policy_command_controller` `kp`, `kd` for `runtime=nodes`).
3. Every input `kind` that is not joint state or IMU is in `topic_input_sources` and `source_to_topic`.
4. Joint names in the bundle are the URDF's (`FR_hip_joint` … `RL_calf_joint`).
5. Outputs are absolute positions (`kind: target/joint/position`). Check by running the bundle with
   `leapp deploy` in simulation: with zero command the targets should be near the stand pose
   (thigh ≈ 0.9, calf ≈ −1.8), not near 0.
6. Test in the harness, hanging, then feet touching, then free.
