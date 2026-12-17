# Isaac ROS Deploy guide

Run a locomotion policy trained in **Isaac Lab / Isaac Sim** on the real Go1 with
[Isaac ROS Deploy](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_deploy/index.html).
You export the policy with **LEAPP** and point one environment variable at the export folder. One `docker compose`
command then stands the robot up and hands it to the policy.

!!! danger "Test every policy with the robot hanging first"
    This is **low-level control**: the policy commands every motor directly, and nothing
    in the Go1 catches it if the policy misbehaves.

    0. Run it on the [simulated Go1](simulation.md) first: same images, same files.
    1. **Every new policy, and every change to a policy or to `params.policy.yaml`, runs first
       with the robot hanging in a harness**, feet just clear of the ground.
       Watch the legs: smooth stepping, no shaking, no joint slamming into a limit.
    2. Then lower the harness until the feet touch the ground, but keep the harness on.
    3. **Only after the policy has proven safe this way, run it without the harness.**

    Always keep the Unitree remote in hand and leave space around the robot.
    The power limit (`power_protect_level` in the URDF, default 1 = 10 %) stays on.

## How it works

```text
runtime:=ros2_control   inference_controller ──────────────────────────────┐
runtime:=nodes          /go1/policy graph ─ joint_commands ─ policy_command_controller ─┤
                                                                                    ▼
                         safety_controller/<joint>/{position,kp,kd}_raw
                                     safety_controller ── position, kp, kd ──▶ Go1 hardware
                                            └─ out of domain ──▶ freeze_controller
```

Isaac ROS Deploy has two runtimes, and both work here:

| `GO1_POLICY_RUNTIME` | Where the policy runs | Use it for |
|---|---|---|
| `ros2_control` (default) | `inference_controller`, inside the controller manager's 500 Hz loop | proprioceptive locomotion: strict timing |
| `nodes` | ROS 2 nodes in `/go1/policy` (InputBuilder → Triton → OutputBuilder) | camera inputs, multi-model graphs, inspecting tensors on topics |

Either way the commands pass through NVIDIA's `safety_controller`. It blends the policy in from
the standing pose and switches to `freeze_controller` if joint velocities leave the allowed range.

## Requirements

Isaac ROS Deploy 5.1 runs on **ROS 2 Lyrical / Ubuntu 24.04 with CUDA 13**. The rest of this repo
uses Jazzy, so the policy has its own image (`docker/Dockerfile`, target `isaac`). It pulls Lyrical,
Isaac ROS, CUDA, TensorRT and Triton from NVIDIA's apt repos.

- **Computer:** x86_64 with an **Ampere-or-newer NVIDIA GPU** and driver ≥ 595 (or a Jetson Thor:
  build with `ISAAC_ROS_SUITE=noble-jetpack`). The Go1's own Jetson Nanos can't run it.
  Connect the computer to the Go1 by **Ethernet**, as for [low-level control](low-level.md).
- **Docker** with the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
- **About 35 GB of free disk** to build the image (~14 GB download; 19.7 GB when done). The build
  takes a while: CUDA, TensorRT, Triton and a CUDA build of PyTorch.

```bash
docker compose --profile policy build
```

## 1. Export the policy with LEAPP

[LEAPP](https://nvidia-isaac.github.io/leapp/) traces your trained policy, including its observation
processing and history buffers. It writes the policy as ONNX plus a YAML that describes every
input and output. See the Isaac Lab guide
[Exporting policies with LEAPP](https://isaac-sim.github.io/IsaacLab/main/source/policy_deployment/05_leapp/exporting_policies_with_leapp.html).

```bash
# in your Isaac Lab workspace, with the task you trained
uv run --extra leapp isaaclab leapp export \
  --rl_library rsl_rl --task <YOUR_TASK> \
  --checkpoint logs/rsl_rl/<experiment>/<run>/model_<N>.pt \
  physics=newton_mjwarp
```

The export is a **folder**, written next to the checkpoint (e.g. `logs/rsl_rl/<experiment>/<run>/leapp`):

```text
leapp/
├── <TASK>.yaml                        # the bundle: inputs, outputs, rate, feedback (pass this folder)
├── <TASK>.onnx                        # the network (+ observation processing)
├── <TASK>_initial_values.safetensors  # initial history / last-action state
├── <TASK>.png                         # graph picture (optional)
└── reference.csv, log.txt, ...        # export checks
```

**Check it in simulation before it gets near the robot:**

```bash
uv run --extra leapp isaaclab leapp deploy --task <YOUR_TASK> \
  --pipeline logs/rsl_rl/<experiment>/<run>/leapp/<TASK>.yaml --viz newton physics=newton_mjwarp
```

Copy the whole export folder to the deploy computer. `config/policies/` is a good place:
it is **git-ignored**, so policies are never pushed.

```bash
config/policies/
├── bare_2950/      # one LEAPP export per folder
└── payload_3800/
```

### What the policy may use

Look at the `kind:` of each input in the bundle YAML. On the Go1 these kinds work:

| Input `kind` | Comes from |
|---|---|
| `state/joint/position`, `state/joint/velocity` | the motors (`ros2_control` runtime: state interfaces; `nodes`: `/go1/joint_states`) |
| `state/body/rotation`, `state/body/angular_velocity` | the IMU (`imu` sensor; `nodes`: `/go1/imu_sensor_broadcaster/imu`) |
| `command/body/velocity` | `/go1/cmd_vel` (`geometry_msgs/Twist`: `linear.x`, `linear.y`, `angular.z`), via `cmd_vel_guard` |
| inputs without a kind (history, last action) | fed back inside the bundle (`feedback_flow`) |

!!! warning "No body linear velocity"
    Low-level mode cannot measure `state/body/linear_velocity` (Isaac Lab's `base_lin_vel`)
    or a height scan. Train without them, or add an estimator that publishes `nav_msgs/Odometry`
    and map it in `params.policy.yaml` (`source_to_topic`).

Outputs must be **absolute** joint position targets, `kind: target/joint/position`.
The policy may also output its own gains (`kind: kp` / `kd`). Joint names must be the URDF's
(`FR_hip_joint` … `RL_calf_joint`), which Isaac Lab's Go1 uses. Their order doesn't matter,
because Isaac ROS Deploy reorders by name.

## 2. Match the training setup

`config/params.policy.yaml` is layered over `params.low.yaml` and mounted, so edits need no rebuild.

| Setting | Key | Value |
|---|---|---|
| Policy rate | `inference_controller.decimation` | `500 / pipeline.configs.frequency` from the bundle YAML: 50 Hz → **10** |
| PD gains (if the policy outputs none) | `safety_controller.kp` / `kd`, `policy_command_controller.kp` / `kd` | your training actuators' stiffness / damping (default 25 / 0.5) |
| Safety trip | `safety_controller.out_of_domain_detection` | mean / max joint speed in rad/s (default 10 / 25) |

Every parameter, what it does and which ones to change for a new policy: [Policy parameters](policy-params.md).

## 3. Test on the simulated Go1

Run the same command against the [simulator](simulation.md). Nothing in your policy or
config changes, only the target:

```bash
GO1_ROBOT_IP=127.0.0.1 LEAPP_POLICY_PATH=./config/policies/bare_2950 \
  docker compose --profile sim --profile policy up
```

Drive it with `cmd_vel` as in step 4. When it walks well, go on.

## 4. Deploy

**Before you start:** robot **lying down**, legs folded. Power it on and put it in low-level mode with the
remote: <kbd>L2</kbd>+<kbd>A</kbd> → <kbd>L2</kbd>+<kbd>B</kbd> → <kbd>L1</kbd>+<kbd>L2</kbd>+<kbd>START</kbd>.
It now sits **damped** (soft legs). The first runs must be in the harness, as above.

```bash
LEAPP_POLICY_PATH=./config/policies/bare_2950 docker compose --profile policy up
```

`LEAPP_POLICY_PATH` is the **export folder**, relative to the repo or absolute. It is mounted read-only at
`/ros2_ws/policy` in the container, which finds the single bundle YAML in it.

The container then runs this sequence, printing each step:

| Step | What happens | Log |
|---|---|---|
| 1 | Starts low-level control; loads the policy controllers (the **first** start builds the TensorRT engine: up to a few minutes) | `[1/5] Waiting for the controller manager ...` |
| 2 | Checks the robot is answering (`joint_states`) and **aborts without moving** if not | `[2/5] Checking the robot is talking ...` |
| 3 | 3 s countdown, then **stands up** in 3 s | `[3/5] STANDING UP in 3 ...` |
| 4 | Holds the stand for **5 s** (`GO1_STAND_HOLD`) | `[4/5] Standing. POLICY TAKES OVER in 5 s ...` |
| 5 | Switches to the policy at blend 0 (holds the pose), sends one zero `cmd_vel`, then blends in to full authority over ~1 s | `[5/5] Starting the policy ...` → `POLICY ACTIVE` |

Then **drive** it, from the devcontainer or any machine on the same ROS network:

```bash
ros2 run go1_tools keyboard_teleop    # publishes /go1/cmd_vel
# or
ros2 topic pub -r 10 /go1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
```

The container keeps printing what controls the robot. If the safety check trips, you get a
`SAFETY TRIPPED` alarm (see [below](#if-something-goes-wrong)).

### Stop

```bash
ros2 run go1_isaac_deploy policy stop   # blend out; stand_controller holds the pose
ros2 run go1_bringup stand down         # lie down, then damping
# now Ctrl-C the container
```

!!! warning "Ctrl-C while standing drops the robot"
    Stopping the container ends low-level control. The legs go to damping and the robot sags to the ground.
    Run `policy stop` and `stand down` first.

### Options

Set these in the shell or in `.env`:

| Variable | Default | |
|---|---|---|
| `LEAPP_POLICY_PATH` | `./config/policies` | LEAPP export folder (**set it**) |
| `GO1_POLICY_RUNTIME` | `ros2_control` | or `nodes` |
| `GO1_STAND_HOLD` | `5` | seconds standing before the policy takes over |
| `GO1_POLICY_AUTOSTART` | `true` | `false`: start nothing; use the manual commands below |
| `GO1_POLICY_PARAMS` | `config/params.policy.yaml` | controller settings |

### Manual control

With `GO1_POLICY_AUTOSTART=false` (or `ros2 launch go1_isaac_deploy go1_policy.launch.py … autostart:=false`), nothing
moves on its own:

```bash
ros2 run go1_bringup stand up
ros2 run go1_isaac_deploy policy start --blend 0.3   # hand over at 30 % authority
ros2 run go1_isaac_deploy policy blend 1.0           # full authority
ros2 run go1_isaac_deploy policy stop
```

Partial blend helps on the first harness runs: the policy's targets are mixed with the standing pose.

### Without a robot

To test walking, use the [simulator](simulation.md) (step 3). For a quick check without a GPU
simulator, `GO1_MOCK_HARDWARE=true` runs the whole sequence on mock hardware: the bundle loads,
the TensorRT engine builds and the hand-over works. Mock hardware echoes commands and has no physics.

```bash
GO1_MOCK_HARDWARE=true LEAPP_POLICY_PATH=./config/policies/payload_3800 \
  docker compose --profile policy up
```

## If something goes wrong

| You see | Meaning | Do |
|---|---|---|
| `No joint_states` | robot off, not wired, or not in low-level mode | nothing moved; fix and restart |
| `Timed out ... waiting for: inference_controller` | the bundle failed to load | read the controller manager errors above it (wrong path, bad YAML, GPU) |
| `expected exactly one LEAPP bundle YAML` | `LEAPP_POLICY_PATH` points at a folder of exports | point it at **one** export folder |
| `Stand-up FAILED` | the legs did not reach the standing pose (blocked, or the driver dropped to damping) | the robot is released to damping; read the driver errors above it |
| `SAFETY TRIPPED` | joint speeds left the allowed range; `freeze_controller` holds the joints | `policy stop`, then `stand down`; retest **in the harness** |
| `legs are in DAMPING` | no controller commands the joints | the robot sags; `stand up` if needed |
| build: `Failed to fetch` / `Some index files failed to download` | a package index did not download (slow or flaky mirror) | build again: finished steps are cached |
| build: `no space left on device` | the image needs ~35 GB free while building | free disk where Docker keeps its data (`docker info`, *Docker Root Dir*) |

!!! note "`safety_controller` is not a safety system"
    NVIDIA describes it as a convenience, not a functional-safety component.
    The harness, the remote and the power limit are your safety system.

## Topics

| Topic | Type | |
|---|---|---|
| `/go1/cmd_vel` | `geometry_msgs/Twist` | velocity command: publish here |
| `/go1/policy/cmd_vel` | `geometry_msgs/Twist` | what the policy reads: `cmd_vel`, or zero after `cmd_vel_timeout` (0.5 s) of silence |
| `/go1/applied_joint_commands` | `isaac_ros_deploy_interfaces/JointCommand` | what the policy asks for, before safety blending |
| `/go1/policy/joint_commands` | `isaac_ros_deploy_interfaces/JointCommand` | `nodes` runtime: policy output |
| `/go1/inference_controller/debug_observation`, `…/debug_action` | `std_msgs/Float64MultiArray` | with `publish_debug_topics: true` |
| param `/go1/safety_controller` `blend_ratio` | double | 0 = hold the standing pose, 1 = policy |
