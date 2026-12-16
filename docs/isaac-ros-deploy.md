# Deploy Isaac Lab policies with Isaac ROS Deploy

A hands-on tutorial. By the end, this repo runs your LEAPP-exported Isaac Lab policies on the Go1, in
two ways:

- **Lightweight policies** that read only the robot's own sensors (joint angles, joint speeds, IMU,
  a velocity command) run **inside the 500 Hz ros2_control loop**, next to the hardware driver.
- **Heavy policies** that also read cameras, depth images or large encoders run as **separate ROS 2
  nodes on the GPU**, and send their joint commands back into ros2_control.

Both paths end in the same safety layer and the same hardware plugin you already have.

!!! info "How to use this guide (tutor mode)"
    Every step has the same parts:

    - **Goal**: what you will have when the step is done.
    - **Why**: the reason, so you can adapt the step to the next policy without this guide.
    - **Do it**: the edit or command.
    - **Check**: how to prove that the step worked before you build on it.
    - **Check yourself**: a question. Answer it in your head, then open the answer.

    Type the code yourself rather than pasting it, and read the comments as you go. Every file here
    is short on purpose. If a check fails, stop and fix it: later steps depend on earlier ones.

!!! warning "What has been tested"
    The bundle tool (Step 2) was tested on synthetic Go1 bundles, and the launch logic (Steps 6–7)
    on stubbed ROS launch APIs. **None of this has run with NVIDIA's controllers yet**, because they
    need an NVIDIA GPU and ROS 2 Lyrical. Every claim about NVIDIA's code below was checked against
    its source (`isaac_ros_deploy` release 5.1, November 2026). The list of open points is in
    [What is still unverified](#what-is-still-unverified).

---

## Part 0 — The ideas

Read this part once before touching code. The steps make much more sense afterwards.

### 0.1 Why not just load the ONNX file?

Isaac Lab hands you a trained network. To use it on a robot you must feed it **exactly** what it saw
in training:

| What training did | What goes wrong if you redo it by hand |
|---|---|
| joint order of the Isaac Lab articulation (`FL_hip, FR_hip, RL_hip, …`) | this repo's order is `FR_hip, FR_thigh, …`: one swap and the robot kicks |
| `joint_pos - default_joint_pos`, scales, clipping | a wrong offset looks like a "bad policy" |
| projected gravity computed from the base quaternion | a wrong quaternion order (`wxyz` vs `xyzw`) flips gravity |
| a history of the last N observations, the last action | forgetting the history silently changes the input |
| action × scale + default pose → PD target, with kp, kd | a wrong gain changes the dynamics the policy learned |
| policy at 50 Hz, PD at a higher rate | running at the wrong rate changes everything |

**LEAPP** records all of this during a short traced rollout in Isaac Lab and exports it as a
**bundle**. The robot only passes in raw sensor values and gets back joint targets and gains. Your
offroad project already exports bundles this way.

**Isaac ROS Deploy** is NVIDIA's C++ runtime that reads such bundles and wires them to a robot.

### 0.2 Anatomy of a bundle

A bundle is a folder:

```text
Go1Offroad-Locomotion-GO1/
├── Go1Offroad-Locomotion-GO1.yaml                       ← the contract (read this!)
├── Go1Offroad-Locomotion-GO1.onnx                       ← the maths (network + pre/post-processing)
└── Go1Offroad-Locomotion-GO1_initial_values.safetensors ← start values of history / last action
```

The YAML is what you need to understand. Shortened, in the style Isaac ROS Deploy reads:

```yaml
models:
  Go1Offroad:                         # one model → ros2_control runtime is possible
    inputs:
    - name: joint_pos
      shape: [1, 12]
      kind: state/joint/position      # ← WHAT it is: picks the converter
      element_names: [null, [FL_hip_joint, FR_hip_joint, ...]]   # ← ORDER the network wants
    - name: root_quat_w
      shape: [1, 4]
      kind: state/body/rotation
      element_names: [null, [w, x, y, z]]   # whatever order Isaac Lab used
    - name: base_velocity
      shape: [1, 3]
      kind: command/body/velocity     # the operator's command → comes from a topic
      element_names: [null, [lin_vel_x, lin_vel_y, ang_vel_z]]
    - name: last_action               # no kind: fed back from an output, see feedback_flow
      shape: [1, 12]
    outputs:
    - name: joint_pos_target
      kind: target/joint/position     # ← written to the position command interfaces
      element_names: [null, [FL_hip_joint, ...]]
    - {name: kp, kind: kp, ...}       # the training gains, exported as outputs
    - {name: kd, kind: kd, ...}
    parameters: {backend: onnx, model_path: Go1Offroad.onnx}
pipeline:
  feedback_flow: {Go1Offroad/last_action_out: [Go1Offroad/last_action]}
  configs: {frequency: 50}            # the policy rate in Hz
```

Remember three words:

- **`kind`** says *what* a tensor is. The runtime picks a converter from it.
- **`element_names`** say *in which order* the network wants the values. The runtime reorders by
  name.
- **feedback** inputs (last action, recurrent state) are filled from an earlier output. You never
  connect them.

### 0.3 Converters, and the one trap

A **converter** turns a robot signal into a tensor (or back). There are two families:

| Converter | Turns | Usable by |
|---|---|---|
| message ↔ tensor | ROS messages (`JointState`, `Imu`, `Twist`, `Image`, …) | both runtimes |
| interface ↔ tensor | ros2_control state / command interfaces | ros2_control runtime only |

A converter does **not** reorder. It reports the names of its values in its own order (the URDF
joint names, or `x, y, z, w` for the IMU). The core then reorders them into the bundle's
`element_names`.

!!! danger "The trap: a name mismatch is skipped silently"
    In `isaac_deploy_core/inference_controller/input/input_term.cpp`, when the converter's names
    and the bundle's names do not match, **no reorder is applied and no error is raised**. The
    values go in the converter's order. Examples: bundle `qx, qy, qz, qw` vs IMU converter
    `x, y, z, w`; bundle `x, y, angular_z` vs Twist converter `lin_vel_x, …`.
    Step 2 builds a tool that catches this before it reaches the robot.

### 0.4 The two runtimes, and which to use

```text
 ros2_control runtime ("ROS2 Control LEAPP Runtime")
 ┌──────────────────── controller_manager, one real-time thread, 500 Hz ────────────────────┐
 │ hw.read() → inference_controller (every 10th tick: build inputs → Triton → outputs)      │
 │           → safety_controller → hw.write()                                               │
 └──────────────────────────────────────────────────────────────────────────────────────────┘

 ROS 2 node runtime ("ROS2 Node LEAPP Runtime")
   topics ─▶ InputBuilderNode ─TensorList─▶ TritonNode (GPU) ─TensorList─▶ OutputBuilderNode
                                                                                 │ JointCommand
 ┌──────────────── controller_manager, 500 Hz ───────────────┐                    ▼
 │ hw.read() → forward_joint_command_controller ◀─── /go1/joint_commands          │
 │           → safety_controller → hw.write()                │
 └───────────────────────────────────────────────────────────┘
```

| | ros2_control runtime | ROS 2 node runtime |
|---|---|---|
| Where it runs | inside `update()` of a controller | its own composable nodes |
| Inputs | state interfaces directly, plus topics (`cmd_vel`) | topics only |
| Timing | hard: same thread as `read()`/`write()`, no DDS hop | soft: messages, queues, scheduler |
| Models per bundle | exactly **one**, `backend: onnx` | many (Triton ensemble) |
| Cameras / images | no | yes |
| Use for | proprioceptive locomotion | vision, depth, VLAs, big encoders |

**Why proprioceptive policies belong in the loop.** The inference runs *synchronously* in the
control thread: the joint angles it reads are the ones `read()` just got, and its targets go out in
the same tick's `write()`. There is no message queue in between, so there is no extra latency and no
jitter from DDS or the scheduler. A small MLP takes well under a millisecond, which fits inside one
2 ms tick at 500 Hz.

**Why heavy policies must not.** A vision encoder can take 10–50 ms. Inside `update()` that would
freeze the whole loop, including the hardware `write()` for every other joint. As separate nodes,
the heavy network runs at its own pace while the 500 Hz loop keeps holding the last command.

??? question "Check yourself: a policy reads joints + IMU + a 64-dim terrain latent from a separate encoder network. Which runtime?"
    The ROS 2 node runtime, if the encoder is part of the same bundle (two models → ros2_control
    refuses multi-model bundles). If the encoder is a *separate* program that publishes the latent
    on a topic, the policy bundle itself is single-model, but there is no built-in converter for a
    custom latent kind in the ros2_control runtime. The clean split is the **hybrid** in Step 14:
    heavy part as nodes, light part in the loop, connected by a topic the light policy has a
    converter for.

### 0.5 The safety chain

Isaac ROS Deploy never lets the policy write the motors directly. Its controllers **chain**:

```text
inference_controller ──writes──▶ safety_controller/FR_hip_joint/position_raw   (a "reference interface")
                                 safety_controller/FR_hip_joint/kp_raw ...
safety_controller    ──writes──▶ FR_hip_joint/position, /velocity, /effort, /kp, /kd   (your hardware)
```

The inference controller gets `command_prefix: safety_controller` and `command_suffix: _raw`, so
`target/joint/position` for `FR_hip_joint` becomes `safety_controller/FR_hip_joint/position_raw`.

The safety controller does three things:

1. **Blending.** `blend_ratio` goes from 0 (ignore the policy, hold the pose the robot had when the
   chain was activated) to 1 (the policy's command). With the default `interpolate` strategy each
   tick computes:

    ```text
    target = base + (command - base) * blend_ratio
    output = reference + clamp(target - reference, -max_velocity*dt, +max_velocity*dt)
    ```

    `max_blend_ratio_speed` limits how fast `blend_ratio` itself can move.

2. **Out-of-domain (OOD) detection.** If any joint moves faster than `max_velocity`, or the mean is
   above `mean_velocity`, it latches an emergency and asks the controller manager to switch to
   `emergency_controller` (we use `freeze_controller`, which holds the current pose).
3. **Gain fallback.** If the policy writes no `kp`/`kd`, it uses its own `kp`/`kd` parameters.

Your hardware plugin adds its own layer underneath: Unitree `PositionLimit`, `PowerProtect`, and
damping on link loss. Neither layer is a certified safety system: keep the remote in hand.

??? question "Check yourself: why must the legs NOT get an `interpolate_max_velocity`?"
    The clamp in the second formula runs on every tick, also at `blend_ratio = 1`. A cap of, say,
    1.5 rad/s would limit every gait step, and the robot would stumble. NVIDIA caps only the G1's
    arms. Use `max_blend_ratio_speed` to ramp the policy in slowly instead.

??? question "Check yourself: the robot stands with stand_controller, then you activate the chain at blend_ratio = 0. What does the robot do?"
    It keeps standing. The interpolate strategy's base is the pose measured at activation (we set
    no `default_position`), so the targets equal the current pose. The gains are the policy's kp/kd
    (or the safety controller's fallback), so it may sag a little compared with stand_controller's
    stiffer 80/3.

### 0.6 What we build in this repo

```text
                         config/policies.yaml  (which policies exist, which runtime)
                                  │
            ros2 launch go1_bringup go1_policy.launch.py policy:=offroad
                                  │
   ┌──────────────────────────────┼─────────────────────────────────────────┐
   │ go1_low.launch.py (unchanged behaviour)  + config/params.policy.yaml    │
   │   controller_manager 500 Hz, Go1LowLevelHardware                        │
   │   joint_state_broadcaster, imu_sensor_broadcaster, stand_controller …   │
   │   + safety_controller, freeze_controller           (loaded, inactive)   │
   │   + inference_controller          (runtime: ros2_control)               │
   │   + forward_joint_command_controller (runtime: nodes)                   │
   └─────────────────────────────────────────────────────────────────────────┘
          runtime: nodes only →  NVIDIA inference graph (InputBuilder → Triton → OutputBuilder)

   ros2 run go1_bringup stand up  →  ros2 run go1_bringup policy start  →  policy blend 1.0
```

| File | Change | Step |
|---|---|---|
| `src/go1_tools/scripts/leapp_bundle` | **new**: inspect / convert bundles | 2 |
| `src/go1_description/xacro/ros2_control.xacro` | rename the IMU sensor to `imu` | 3 |
| `config/params.low.yaml`, `docs/low-level.md` | follow the rename | 3 |
| `config/params.policy.yaml` | **new**: NVIDIA's controllers, Go1 values | 4 |
| `config/policies.yaml` | **new**: one entry per policy | 5 |
| `src/go1_bringup/launch/go1_low.launch.py` | second params file, a service remap | 6 |
| `src/go1_bringup/launch/go1_policy.launch.py` | **new**: launches a policy | 7 |
| `src/go1_bringup/scripts/policy` | **new**: start / blend / stop | 8 |
| `src/go1_bringup/{package.xml,CMakeLists.txt}`, `src/go1_tools/…` | dependencies, install | 8 |
| `src/go1_tools/scripts/depth_to_tensor` | **new** (heavy policies) | 13 |

Notice what is **not** in the list: the C++ hardware plugin. Your `Go1LowLevelHardware` already
exposes exactly what NVIDIA's controllers claim: per joint `position, velocity, effort, kp, kd`
commands and `position, velocity` states. Its NaN-means-unset fallback also matches how the
inference controller invalidates commands. "Bring your own embodiment" is mostly done already.

### 0.7 Platform: which computer, which ROS

From the Isaac ROS Deploy docs (*Supported Platforms*):

| Platform | Requirement |
|---|---|
| Jetson | Jetson Orin or Thor, **JetPack 7.2**, 128 GB+ NVMe |
| x86_64 | Ampere or newer NVIDIA GPU (8 GB+), Ubuntu 24.04, CUDA 13.2+, driver 595+ |
| ROS | **ROS 2 Lyrical** ("All Isaac ROS packages are designed and tested to be compatible with ROS 2 Lyrical") |

Consequences for the Go1:

- Inference runs through **NVIDIA Triton** and needs CUDA, **even on mock hardware**. A laptop
  without an NVIDIA GPU cannot run it.
- The Go1's own computers are too old for JetPack 7.2. Mount a Jetson Orin on the robot (or tether a
  GPU PC) on the robot's wired network `192.168.123.x`, exactly as your low-level mode already
  requires.
- This repo targets **Jazzy**. Parts of Isaac ROS Deploy's source have `jazzy` conditions, but NVIDIA
  tests and ships binaries only for Lyrical. Run the policy stack on **Lyrical**. Your
  `unitree-go1-offroad-ppo` session reported that this repo builds on Lyrical without source
  changes.

---

## Part 1 — Lightweight policies in the ros2_control loop

### Step 1 — Environment

**Goal.** This repo builds and runs low-level mock mode inside an Isaac ROS (Lyrical) environment
with Isaac ROS Deploy installed.

**Why.** Every later check needs NVIDIA's controllers loadable by your controller manager. Doing
this first separates "my environment is wrong" from "my config is wrong".

**Do it.**

1. On the Jetson (or GPU PC), follow NVIDIA's
   [Getting Started](https://nvidia-isaac-ros.github.io/getting_started/index.html) to install the
   Isaac ROS CLI, then enter the environment with `isaac-ros activate`.
2. Install the runtime. The AGILE tutorial installs its whole stack with
   `sudo apt-get install -y ros-lyrical-unitree-g1-bringup`. Isaac ROS Deploy alone is the
   metapackage `isaac_ros_deploy`; its apt name follows the same `ros-lyrical-…` pattern. You can
   also build it from source next to this repo (the tutorial's *Build from Source* tab).
3. Put this repo in the workspace and point the driver at the Unitree SDK submodule:

    ```bash
    cd ${ISAAC_ROS_WS}/src && git clone --recursive https://github.com/sattwik-sahu/unitree_go1_ros.git
    ```

    ```bash
    cd ${ISAAC_ROS_WS}/src/unitree_go1_ros && git lfs pull
    ```

    ```bash
    export UNITREE_SDK_DIR=${ISAAC_ROS_WS}/src/unitree_go1_ros/utils/unitree_legged_sdk
    ```

    `go1_driver/CMakeLists.txt` needs `UNITREE_SDK_DIR` and picks `lib/cpp/arm64` on the Jetson
    by itself. Put the `export` in your shell profile.

4. Install dependencies and build:

    ```bash
    cd ${ISAAC_ROS_WS} && rosdep install --from-paths src/unitree_go1_ros --ignore-src -y
    ```

    ```bash
    colcon build --symlink-install --packages-up-to go1_bringup go1_tools && source install/setup.bash
    ```

**Check.**

```bash
ros2 launch go1_bringup go1_low.launch.py params_file:=$PWD/src/unitree_go1_ros/config/params.low.yaml use_mock_hardware:=true
```

In a second terminal: `ros2 run go1_bringup stand up` must succeed. Then check that NVIDIA's plugins
are visible to pluginlib:

```bash
ros2 pkg prefix isaac_ros_deploy_ros2_control
```

??? question "Check yourself: why build Jazzy-era code on Lyrical rather than Isaac ROS Deploy on Jazzy?"
    Your code is small and uses stable ros2_control APIs. Isaac ROS Deploy depends on Triton, CUDA
    13, `isaac_common` and Lyrical message packages (`tensor_msgs/ExperimentalTensor` in the node
    runtime). Porting the small thing to the platform of the big thing is far less work, and you
    stay on NVIDIA's tested path.

### Step 2 — Read your bundle before anything else

**Goal.** A tool, `leapp_bundle`, that prints how every input and output of a bundle will be
connected, and converts newer bundles into the format Isaac ROS Deploy reads.

**Why.** Two reasons, both found by reading the source:

1. **Two annotation styles exist.** Isaac ROS Deploy 5.1 matches only the *legacy* LEAPP style:
   `kind: state/joint/position` with `element_names`. Isaac Lab's exporter (leapp 0.8.1) documents
   that "new exports use the LEAPP 0.8.1 axis format": `kind: joint/position` with `axes:`, and
   component names like `qx, qy, qz, qw` or `x, y, angular_z`. Fed to the runtime unchanged, those
   inputs get no converter, so they are zeros or never connected.
2. **The silent-reorder trap** from 0.3. The tool prints the names next to each other, so you see
   a mismatch.

Which style your offroad bundle uses depends on your leapp version. The tool tells you.

**Do it.** Create `src/go1_tools/scripts/leapp_bundle`:

```python
#!/usr/bin/env python3
"""Inspect a LEAPP bundle and make it readable by Isaac ROS Deploy.

    ros2 run go1_tools leapp_bundle check   <bundle>.yaml
    ros2 run go1_tools leapp_bundle convert <bundle>.yaml   # writes <bundle>.isaac_ros.yaml

`check` prints every input and output: its kind, shape and element names, and
how Isaac ROS Deploy will connect it (robot state interface, ROS topic,
command interface, feedback, or nothing at all).

`convert` is only needed when the bundle uses LEAPP's newer annotation style
(`kind: joint/position` + `axes:`). Isaac ROS Deploy (release 5.1) only
understands the older style (`kind: state/joint/position` + `element_names:`).
It writes a converted copy next to the original, so the ONNX path still works.
"""

import argparse
import copy
import sys
from pathlib import Path

import yaml

# ---------------------------------------------------------------------------
# What the runtimes understand (copied from the Isaac ROS Deploy converter
# catalog, release 5.1). Update these sets if NVIDIA adds converters.
# ---------------------------------------------------------------------------
STATE_INTERFACE_KINDS = {  # ros2_control: read straight from the hardware
    'state/joint/position', 'state/joint/velocity',
    'state/body/rotation', 'state/body/angular_velocity',
}
TOPIC_INPUT_KINDS = {  # both runtimes: subscribe to a ROS topic
    'state/joint/position', 'state/joint/velocity', 'state/body/position',
    'state/body/rotation', 'state/body/rotation_6d', 'state/body/angular_velocity',
    'state/body/linear_velocity', 'state/camera/image', 'command/body/velocity',
    'command/body/velocity_height', 'command/body/rotation',
    'command/body/target_position', 'command/body/target_rotation',
    'command/joint/position', 'command/joint/velocity',
}
COMMAND_INTERFACE_KINDS = {'target/joint/position', 'kp', 'kd'}  # ros2_control outputs
TOPIC_OUTPUT_KINDS = {  # ROS 2 node runtime outputs
    'joint_pos_targets', 'target/joint/position', 'actions', 'joint_vel_targets',
    'joint_effort_targets', 'target/joint/effort', 'stiffness_targets', 'kp',
    'damping_targets', 'kd', 'body_rot_target', 'body_ang_vel_target',
    'velocity_command',
}

# ---------------------------------------------------------------------------
# New LEAPP style -> old style. Inputs depend on is_setpoint (a command the
# operator gives) vs. a measurement; outputs are always targets.
# ---------------------------------------------------------------------------
NEW_TO_OLD_STATE = {
    'joint/position': 'state/joint/position',
    'joint/velocity': 'state/joint/velocity',
    'joint/effort': 'state/joint/effort',
    'frame/position': 'state/body/position',
    'frame/orientation': 'state/body/rotation',
    'frame/angular_velocity': 'state/body/angular_velocity',
    'frame/linear_velocity': 'state/body/linear_velocity',
}
NEW_TO_OLD_SETPOINT = {
    'joint/position': 'command/joint/position',
    'joint/velocity': 'command/joint/velocity',
    'frame/twist': 'command/body/velocity',
    'frame/orientation': 'command/body/rotation',
}
NEW_TO_OLD_OUTPUT = {
    'joint/position': 'target/joint/position',
    'joint/effort': 'target/joint/effort',
    'frame/twist': 'velocity_command',
}
# Component names the Isaac ROS converters report (they reorder by name!).
RENAME_COMPONENTS = {
    'state/body/rotation': {'qx': 'x', 'qy': 'y', 'qz': 'z', 'qw': 'w'},
    'state/body/angular_velocity': {'angular_x': 'x', 'angular_y': 'y', 'angular_z': 'z'},
    'command/body/velocity': {
        'x': 'lin_vel_x', 'y': 'lin_vel_y', 'z': 'lin_vel_z',
        'angular_x': 'ang_vel_x', 'angular_y': 'ang_vel_y', 'angular_z': 'ang_vel_z',
    },
}


def load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def is_new_style(term):
    """New style = has `axes`, or a kind without a state/command/target prefix."""
    kind = term.get('kind') or ''
    return 'axes' in term or kind in NEW_TO_OLD_STATE or kind in NEW_TO_OLD_OUTPUT \
        or kind in NEW_TO_OLD_SETPOINT


def names_of(term):
    """Last non-empty name list of a term, in either style (for printing)."""
    if term.get('element_names'):
        lists = [n for n in term['element_names'] if isinstance(n, list) and n]
        return lists[-1] if lists else None
    for axis in reversed(term.get('axes') or []):
        if axis and axis.get('names'):
            return axis['names']
    return None


def feedback_inputs(cfg):
    """Inputs fed back from an output (e.g. last_action, RNN state)."""
    fed = set()
    for targets in (cfg.get('pipeline', {}).get('feedback_flow') or {}).values():
        for target in targets or []:
            fed.add(target.split('/')[-1])
    return fed


def route_input(kind, feedback):
    if feedback:
        return 'feedback (filled from a previous output, no topic needed)'
    if not kind:
        return 'no kind -> ROS 2 node runtime: raw TensorList topic; ros2_control: zeros!'
    ros2c = 'robot state interface' if kind in STATE_INTERFACE_KINDS else (
        'ROS topic' if kind in TOPIC_INPUT_KINDS else 'NOT CONNECTED (zeros)')
    nodes = 'ROS topic' if kind in TOPIC_INPUT_KINDS else 'NOT CONNECTED'
    return f'ros2_control: {ros2c} | node runtime: {nodes}'


def route_output(kind):
    ros2c = 'command interface' if kind in COMMAND_INTERFACE_KINDS else 'not written'
    nodes = 'ROS message' if kind in TOPIC_OUTPUT_KINDS else 'not published'
    return f'ros2_control: {ros2c} | node runtime: {nodes}'


def check(path):
    cfg = load(path)
    models = cfg.get('models', {})
    fed = feedback_inputs(cfg)
    freq = (cfg.get('pipeline', {}).get('configs') or {}).get('frequency')
    print(f'Bundle: {path}')
    print(f'Models: {len(models)} ({", ".join(models)})  -> '
          + ('ros2_control runtime possible' if len(models) == 1
             else 'needs the ROS 2 node runtime (multi-model)'))
    print(f'Policy frequency: {freq} Hz' if freq else 'Policy frequency: not declared')
    new_style = False
    for model_name, model in models.items():
        backend = (model.get('parameters') or {}).get('backend')
        print(f'\n[{model_name}]  backend={backend}  model_path='
              f'{(model.get("parameters") or {}).get("model_path")}')
        for term in model.get('inputs') or []:
            new_style |= is_new_style(term)
            kind = term.get('kind')
            print(f'  in  {term["name"]:<28} {str(kind):<30} {term.get("shape")}')
            if names_of(term):
                print(f'        names: {names_of(term)}')
            print(f'        -> {route_input(kind, term["name"] in fed)}')
        for term in model.get('outputs') or []:
            new_style |= is_new_style(term)
            kind = term.get('kind')
            print(f'  out {term["name"]:<28} {str(kind):<30} {term.get("shape")}')
            if names_of(term):
                print(f'        names: {names_of(term)}')
            print(f'        -> {route_output(kind)}')
    if new_style:
        print('\nThis bundle uses the NEW LEAPP annotation style (axes / joint/position).'
              '\nIsaac ROS Deploy 5.1 will not recognise it. Run:'
              f'\n  leapp_bundle convert {path}')
    return 0


def axes_to_element_names(term):
    """[{kind: system}, {kind: element, names: [...]}] -> [null, [...]]."""
    element_names, period = [], None
    for axis in term['axes']:
        axis = axis or {}
        if axis.get('kind') == 'time':
            element_names.append('__temporal_axis__')
            period = axis.get('period_ms')
        else:
            element_names.append(list(axis['names']) if axis.get('names') else None)
    return element_names, period


def convert_term(term, mapping, is_input):
    term = copy.deepcopy(term)
    kind = term.get('kind')
    if is_input:
        table = NEW_TO_OLD_SETPOINT if term.get('is_setpoint') else NEW_TO_OLD_STATE
    else:
        table = NEW_TO_OLD_OUTPUT
    if kind in table:
        term['kind'] = table[kind]
        mapping.append(f'{term["name"]}: {kind} -> {term["kind"]}')
    if 'axes' in term:
        element_names, period = axes_to_element_names(term)
        rename = RENAME_COMPONENTS.get(term.get('kind'), {})
        element_names = [
            [rename.get(n, n) for n in names] if isinstance(names, list) else names
            for names in element_names
        ]
        term['element_names'] = element_names
        if period is not None:
            term['temporal_period_ms'] = period
        del term['axes']
    term.pop('is_setpoint', None)
    term.pop('spatial', None)
    return term


def convert(path):
    cfg = load(path)
    mapping = []
    for model in cfg.get('models', {}).values():
        model['inputs'] = [convert_term(t, mapping, True) for t in model.get('inputs') or []]
        model['outputs'] = [convert_term(t, mapping, False) for t in model.get('outputs') or []]
    out = Path(path).with_suffix('.isaac_ros.yaml')
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    print('\n'.join(mapping) if mapping else 'No kinds needed renaming.')
    print(f'Wrote {out}  (same folder, so relative model_path still resolves)')
    print('Run `leapp_bundle check` on it and read every line before using it.')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('action', choices=['check', 'convert'])
    parser.add_argument('bundle', help='path to the LEAPP bundle YAML')
    args = parser.parse_args()
    sys.exit(check(args.bundle) if args.action == 'check' else convert(args.bundle))


if __name__ == '__main__':
    main()
```

Make it executable (`chmod +x`) and install it in `src/go1_tools/CMakeLists.txt`:

```cmake
install(PROGRAMS scripts/keyboard_teleop scripts/leapp_bundle DESTINATION lib/${PROJECT_NAME})
```

Add `<exec_depend>python3-yaml</exec_depend>` to `src/go1_tools/package.xml`, then rebuild.

**Check.** Copy the bundle folder to the Jetson (keep it together; the YAML points to the ONNX file
by a relative path), then:

```bash
ros2 run go1_tools leapp_bundle check ~/policies/go1_offroad/Go1Offroad-Locomotion-GO1.yaml
```

Read every line. For a proprioceptive locomotion policy you want exactly this pattern:

```text
in  joint_pos        state/joint/position         -> ros2_control: robot state interface
in  joint_vel        state/joint/velocity         -> ros2_control: robot state interface
in  root_quat_w      state/body/rotation          -> ros2_control: robot state interface
      names: ['x','y','z','w']  (or w,x,y,z: any order made of x,y,z,w is fine)
in  root_ang_vel_b   state/body/angular_velocity  -> ros2_control: robot state interface
in  base_velocity    command/body/velocity        -> ros2_control: ROS topic
      names: ['lin_vel_x','lin_vel_y','ang_vel_z']
in  last_action      None                         -> feedback
out joint_pos_target target/joint/position        -> ros2_control: command interface
out kp / kd          kp / kd                      -> ros2_control: command interface
```

If the tool says *NEW LEAPP annotation style*, run `leapp_bundle convert <bundle>.yaml`, then
`check` the produced `<bundle>.isaac_ros.yaml`, and use that file from now on.

Also note three numbers for later: the **frequency** (50 Hz → `decimation: 10` at 500 Hz), and the
**kp / kd values**. Get the gains from Isaac Lab's actuator config, or by printing the bundle's `kp`
output in Step 9. The Go1 actuator in Isaac Lab uses 25 / 0.5; your offroad session reported the
same.

!!! tip "Validate the bundle in simulation first"
    `isaaclab leapp deploy --task Go1Offroad-Locomotion-GO1 --pipeline <bundle>.yaml` runs the
    *exported* bundle in Isaac Lab. If it walks there, any later failure is in the wiring, not the
    export.

??? question "Check yourself: why does Isaac Lab export the base quaternion and not projected gravity?"
    A robot has an IMU orientation, not a "projected gravity" sensor. Isaac Lab's exporter wraps
    `projected_gravity` so the graph input is `root_quat_w`, and the projection runs inside the ONNX.
    The runtime only has to deliver a quaternion, in the order the bundle names.

### Step 3 — Rename the IMU sensor to `imu`

**Goal.** The ros2_control IMU state interfaces are called `imu/orientation.x` … and
`imu/angular_velocity.x` ….

**Why.** NVIDIA's IMU state-interface converter hardcodes that prefix
(`state_interface_converters.cpp`: `ImuStateConverter("imu/orientation", {"x","y","z","w"})`), and
ignores the `input_interfaces.<source>` override that works for other kinds. Your sensor is called
`imu_sensor`, so the controller would fail to claim `imu/orientation.x`. Renaming one sensor is the
smallest fix.

**Do it.** In `src/go1_description/xacro/ros2_control.xacro`:

```diff
-                    <param name="imu_sensor">imu_sensor</param>
+                    <param name="imu_sensor">imu</param>
 ...
-            <sensor name="imu_sensor">
+            <sensor name="imu">
```

Also update the header comment of that file. In `config/params.low.yaml`:

```diff
 /**/imu_sensor_broadcaster:
   ros__parameters:
-    sensor_name: imu_sensor
+    sensor_name: imu
```

And in `docs/low-level.md`, the line `Sensors: imu_sensor (…)` becomes `imu`. The C++ plugin needs no
change: it reads the name from the `imu_sensor` hardware parameter. The topic
`/go1/imu_sensor_broadcaster/imu` keeps its name, because it comes from the broadcaster's name.

**Check.** With mock low-level running:

```bash
ros2 control list_hardware_interfaces -c /go1/controller_manager | grep imu
```

You must see `imu/orientation.x` … `imu/angular_velocity.z`, and
`ros2 topic echo /go1/imu_sensor_broadcaster/imu --once` must still work.

??? question "Check yourself: the Go1 SDK gives the quaternion as (w, x, y, z). Does the policy see it in that order?"
    No. Your plugin already writes the state interfaces as x, y, z, w. The converter reports
    `x, y, z, w`, and the core reorders into whatever order the bundle's `element_names` give. The
    names are what make this safe, provided they really are `x, y, z, w` (Step 2).

### Step 4 — Configure NVIDIA's controllers for the Go1

**Goal.** One parameter file that declares the inference, safety, freeze and forwarding
controllers with Go1 values.

**Why.** ros2_control learns about a controller from two things: its **type** under
`controller_manager` and its own **parameters**. We keep them out of `params.low.yaml` so plain
low-level mode stays exactly as it is.

**Do it.** Create `config/params.policy.yaml`:

```yaml
# Isaac ROS Deploy controllers for the Go1 ("policy mode").
#
# go1_policy.launch.py loads this file AFTER params.low.yaml, so everything in
# params.low.yaml (hardware, broadcasters, stand_controller, ...) still exists.
# It also overrides a few inference_controller values per policy, from
# config/policies.yaml.
#
# The chain (ros2_control runtime):
#   inference_controller --writes--> safety_controller/<joint>/{position,kp,kd}_raw
#   safety_controller    --writes--> <joint>/{position,velocity,effort,kp,kd}   (hardware)
# The chain (ROS 2 node runtime):
#   inference graph --JointCommand topic--> forward_joint_command_controller
#   forward_joint_command_controller --writes--> safety_controller/<joint>/*_raw
#   safety_controller --writes--> hardware

/**/controller_manager:
  ros__parameters:
    # ROS 2 Lyrical defaults this to true. It then deactivates the whole chain
    # if a joint is measured >0.5 deg past its URDF limit (Go1 calves get close
    # when lying down). The safety_controller and Unitree's PositionLimit own
    # limits instead. Same choice as NVIDIA's G1 config.
    enforce_command_limits: false

    inference_controller:
      type: isaac_ros_deploy_ros2_control/InferenceController
    safety_controller:
      type: isaac_ros_deploy_ros2_control/SafetyController
    forward_joint_command_controller:
      type: isaac_ros_deploy_ros2_control/ForwardJointCommandController
    freeze_controller:
      type: isaac_ros_deploy_ros2_control/FreezeController

/**/inference_controller:
  ros__parameters:
    config_path: ""            # set per policy by go1_policy.launch.py
    decimation: 10             # 500 Hz loop / 10 = 50 Hz policy (the training rate)
    # Write into the safety controller's *_raw reference interfaces, not into
    # the hardware: safety_controller/FR_hip_joint/position_raw, ...
    command_prefix: safety_controller
    command_suffix: _raw
    # 0 = never treat a topic input (cmd_vel) as stale. See the guide, Step 9.
    topic_input_timeout_ms: 0.0
    # Turn on while debugging: ~/debug_observation and ~/debug_action
    publish_debug_topics: false

/**/safety_controller:
  ros__parameters:
    joints:
      - FR_hip_joint
      - FR_thigh_joint
      - FR_calf_joint
      - FL_hip_joint
      - FL_thigh_joint
      - FL_calf_joint
      - RR_hip_joint
      - RR_thigh_joint
      - RR_calf_joint
      - RL_hip_joint
      - RL_thigh_joint
      - RL_calf_joint
    # blend_ratio 0 = hold the pose the robot had when the chain was activated;
    # 1 = the policy's command. Always start at 0; raise it by hand.
    blend_strategy: interpolate
    blend_ratio: 0.0
    max_blend_ratio_speed: 0.2   # 0 -> 1 takes at least 5 s
    # NO interpolate_max_velocity on the legs: it also caps the policy at
    # blend_ratio = 1 and would cripple the gait.
    # Gains used when the policy does not output kp/kd. MUST equal training.
    kp:
      ".*": 25.0
    kd:
      ".*": 0.5
    out_of_domain_detection:
      velocity_threshold:
        # Starting points only. Record a rosbag of a good run and set these
        # ~1.5x above the largest values you see (guide, Step 10).
        max_velocity: 28.0       # rad/s, any single joint
        mean_velocity: 12.0      # rad/s, mean over the 12 joints
      emergency_controller: freeze_controller
      switch_timeout: 2.0

/**/freeze_controller:
  ros__parameters:
    joints:
      - FR_hip_joint
      - FR_thigh_joint
      - FR_calf_joint
      - FL_hip_joint
      - FL_thigh_joint
      - FL_calf_joint
      - RR_hip_joint
      - RR_thigh_joint
      - RR_calf_joint
      - RL_hip_joint
      - RL_thigh_joint
      - RL_calf_joint
    # Holds the pose it finds. Same gains stand_controller gets from the URDF.
    kp:
      ".*": 80.0
    kd:
      ".*": 3.0

/**/forward_joint_command_controller:
  ros__parameters:
    joints:
      - FR_hip_joint
      - FR_thigh_joint
      - FR_calf_joint
      - FL_hip_joint
      - FL_thigh_joint
      - FL_calf_joint
      - RR_hip_joint
      - RR_thigh_joint
      - RR_calf_joint
      - RL_hip_joint
      - RL_thigh_joint
      - RL_calf_joint
    joint_command_topic: joint_commands   # relative -> /<namespace>/joint_commands
    command_prefix: safety_controller
    command_suffix: _raw
    kp:
      ".*": 25.0
    kd:
      ".*": 0.5
```

Walk through it:

- **`decimation: 10`**: the inference runs every 10th tick of the 500 Hz loop, which gives 50 Hz,
  the training rate. If you ever change `update_rate`, change this too.
- **`command_prefix` / `command_suffix`**: this is what makes it a chain (0.5).
- **`kp`/`kd` maps**: `".*"` is a regex over joint names. Policies that output their own gains
  override these; the values matter for policies that do not, and for the moment before the first
  inference.
- **`max_blend_ratio_speed: 0.2`**: even if you type `blend 1.0`, the ramp takes 5 s.
- **OOD thresholds**: placeholders. Step 11 shows how to set them from data.
- **`freeze_controller`** claims the hardware interfaces directly, so the emergency switch also
  deactivates the safety chain. It uses the stand gains, because those are known to hold this robot.

??? question "Check yourself: why does safety_controller claim velocity and effort too, when the policy only sends position + gains?"
    Your hardware computes `tau = kp(q*-q) + kd(dq*-dq) + tau_ff`. The safety controller writes
    `dq* = 0` and `tau_ff = 0` (NaN references become 0), which is exactly the PD Isaac Lab
    simulated. Owning all five interfaces also means no other controller can sneak in a velocity or
    torque while the policy runs.

### Step 5 — A registry of policies

**Goal.** One small file that lists every policy, its bundle and its runtime.

**Why.** You will deploy many policies (one per paper). Without a registry, each would need its own
launch file. NVIDIA's G1 example uses `controller_groups.yaml` for the same purpose; note that
`controller_groups.yaml` is read by NVIDIA's *G1 launch file*, not by the runtime. Ours is read by
our launch file, so it can be simpler.

**Do it.** Create `config/policies.yaml`:

```yaml
# Every policy the Go1 can run. Pick one at launch:
#   ros2 launch go1_bringup go1_policy.launch.py policy:=offroad params_file:=...
#
# This file is read by OUR launch file (go1_policy.launch.py), not by NVIDIA
# code. It plays the role of controller_groups.yaml in NVIDIA's G1 example.
#
# Keys:
#   runtime:          ros2_control  - policy runs inside the 500 Hz control loop
#                     nodes         - policy runs in its own ROS 2 nodes (GPU, cameras)
#   bundle:           LEAPP bundle YAML (absolute path; ~ is expanded)
#   decimation:       ros2_control only: loop rate / policy rate
#   publish_rate:     nodes only: Hz, 0 = use the bundle's frequency
#   source_to_topic:  bundle input source -> ROS topic. Relative topics get the
#                     robot namespace (cmd_vel -> /go1/cmd_vel).
#   safety:           optional overrides for safety_controller (e.g. gains)

offroad:
  runtime: ros2_control
  bundle: ~/policies/go1_offroad/Go1Offroad-Locomotion-GO1.yaml
  decimation: 10
  source_to_topic:
    command/body/velocity: cmd_vel

# Example of a heavier policy. Not usable until you have such a bundle.
depth_walker:
  runtime: nodes
  bundle: ~/policies/depth_walker/depth_walker.yaml
  publish_rate: 0.0
  source_to_topic:
    state/joint/position: joint_states
    state/joint/velocity: joint_states
    state/body/rotation: imu_sensor_broadcaster/imu
    state/body/angular_velocity: imu_sensor_broadcaster/imu
    command/body/velocity: cmd_vel
    depth: /camera/depth_tensor        # an input WITHOUT a kind -> TensorList topic
```

Change the `offroad` bundle path to where you copied it (use the `.isaac_ros.yaml` file if you
converted it). The `source_to_topic` key must be the bundle input's **source name**. For Isaac Lab
bundles that is normally the `kind` (`command/body/velocity`), as in NVIDIA's examples.

??? question "Check yourself: why is joint_states not listed for the offroad policy?"
    In the ros2_control runtime, joint positions, velocities and the IMU come straight from state
    interfaces: the controller reads the same memory the hardware plugin just wrote. Only the
    velocity command comes from a topic. In the node runtime (`depth_walker`) everything is a
    topic, so joints and IMU must be mapped.

### Step 6 — Let go1_low.launch.py take a second parameter file

**Goal.** `go1_low.launch.py` accepts `extra_params_file`, and remaps one service name.

**Why.**

1. **Parameters are read at startup.** `ros2_control_node` and the spawners must receive
   `params.policy.yaml` when they start, and the policy launch must not duplicate the low-level
   launch. So the low-level launch learns to load an optional second file. Later files override
   earlier ones.
2. **A namespace bug.** `SafetyController` calls its emergency switch at the *absolute* name
   `/controller_manager/switch_controller` (`safety_controller.cpp`, `kSwitchControllerService`).
   Your controller manager lives in `/go1`, so its service is
   `/go1/controller_manager/switch_controller`. Without a remap, the OOD detector would trip and
   then wait in vain: **no emergency stop**. A process-wide remap on `ros2_control_node` redirects
   it, because the controllers run inside that process.
3. Both need the real argument values, so the nodes are built in an `OpaqueFunction`, like
   `robot_model()` already is.

**Do it.** The full diff:

```diff
--- a/src/go1_bringup/launch/go1_low.launch.py
+++ b/src/go1_bringup/launch/go1_low.launch.py
@@ -14,6 +14,9 @@
 
 Launch arguments:
     params_file:        Low-level parameters YAML (required).
+    extra_params_file:  Optional second YAML, loaded after params_file (its
+                        values win). go1_policy.launch.py uses it to add the
+                        Isaac ROS Deploy controllers.
     namespace:          Namespace for nodes and topics (default ``go1``).
     use_mock_hardware:  ``true`` = no robot needed.
 
@@ -34,6 +37,10 @@
 #: Keys copied from the params file's ``go1_hardware`` block into the URDF.
 UDP_KEYS = ("robot_ip", "robot_port", "local_port")
 
+#: Isaac ROS Deploy's SafetyController calls this ABSOLUTE service name for its
+#: emergency switch. Our controller_manager lives in <namespace>, so we remap it.
+SWITCH_SERVICE = "/controller_manager/switch_controller"
+
 
 def read_hardware_params(params_file):
     """Return the ``go1_hardware`` block of a ROS 2 params YAML as ``{str: str}``.
@@ -68,30 +75,34 @@
     ]
 
 
-def generate_launch_description():
-    """Build the launch description."""
-    namespace = LaunchConfiguration("namespace")
-    params_file = LaunchConfiguration("params_file")
+def control_nodes(context):
+    """controller_manager + spawners. A function, because the parameter-file
+    list and the remapping depend on launch arguments."""
+    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
+    param_files = [LaunchConfiguration("params_file").perform(context)]
+    extra = LaunchConfiguration("extra_params_file").perform(context)
+    if extra:
+        param_files.append(extra)  # later files override earlier ones
+
+    # URDF comes from robot_state_publisher's topic in the same namespace
+    remappings = [("~/robot_description", "robot_description")]
+    if namespace:
+        remappings.append((SWITCH_SERVICE, f"/{namespace}{SWITCH_SERVICE}"))
 
     controller_manager = Node(
         package="controller_manager",
         executable="ros2_control_node",
         namespace=namespace,
-        parameters=[params_file],
-        # URDF comes from robot_state_publisher's topic in the same namespace
-        remappings=[("~/robot_description", "robot_description")],
+        parameters=param_files,
+        remappings=remappings,
         output="screen",
     )
 
     def spawner(*controllers, inactive=False):
         """Spawner node that loads (and, unless inactive, activates) controllers."""
-        args = [
-            *controllers,
-            "--controller-manager",
-            "controller_manager",
-            "--param-file",
-            params_file,
-        ]
+        args = [*controllers, "--controller-manager", "controller_manager"]
+        for f in param_files:
+            args += ["--param-file", f]
         if inactive:
             args.append("--inactive")
         return Node(
@@ -102,6 +113,23 @@
             output="screen",
         )
 
+    return [
+        controller_manager,
+        spawner("joint_state_broadcaster", "imu_sensor_broadcaster"),
+        spawner(
+            "stand_controller",
+            "position_controller",
+            "velocity_controller",
+            "effort_controller",
+            "kp_controller",
+            "kd_controller",
+            inactive=True,
+        ),
+    ]
+
+
+def generate_launch_description():
+    """Build the launch description."""
     return LaunchDescription(
         [
             DeclareLaunchArgument(
@@ -115,21 +143,16 @@
                 description="Full path to the Go1 low-level parameters YAML",
             ),
             DeclareLaunchArgument(
+                "extra_params_file",
+                default_value="",
+                description="Optional YAML loaded after params_file (e.g. policy controllers)",
+            ),
+            DeclareLaunchArgument(
                 "use_mock_hardware",
                 default_value="false",
                 description="Simulate the robot (mock_components) - no robot needed",
             ),
             OpaqueFunction(function=robot_model),
-            controller_manager,
-            spawner("joint_state_broadcaster", "imu_sensor_broadcaster"),
-            spawner(
-                "stand_controller",
-                "position_controller",
-                "velocity_controller",
-                "effort_controller",
-                "kp_controller",
-                "kd_controller",
-                inactive=True,
-            ),
+            OpaqueFunction(function=control_nodes),
         ]
     )
```

**Check.** Plain low-level mode must behave exactly as before (no `extra_params_file` given):
repeat Step 1's check. The remap itself is tested in Step 9.

??? question "Check yourself: why is the remap skipped when namespace is empty?"
    Then the controller manager's service already *is* `/controller_manager/switch_controller`,
    and the rule would map it onto itself. Building `f"/{namespace}..."` with an empty namespace
    would also give an invalid name starting with `//`.

### Step 7 — The policy launch file

**Goal.** `ros2 launch go1_bringup go1_policy.launch.py policy:=offroad …` starts the robot stack
with that policy's controllers loaded, inactive.

**Why each part exists:**

1. **Read the registry entry**, and fail early with a clear message (unknown policy, missing bundle)
   rather than with a cryptic controller error 20 lines later.
2. **Merge `params.policy.yaml` with per-policy values** (bundle path, decimation, topics) into one
   temporary YAML. NVIDIA's G1 launch does the same. `NoAliasDumper` matters: PyYAML writes
   repeated lists as `&id001` anchors, which ROS parameter files must not contain.
3. **Include `go1_low.launch.py`** with that file as `extra_params_file`.
4. **Spawn the policy controllers `--inactive`.** Loading runs `on_configure()`, and that is where
   the inference controller parses the bundle and **warms up TensorRT** (NVIDIA's comment: the
   first inference would otherwise block the real-time thread for ~400 ms). So configure at launch,
   activate later, on purpose.
5. **Node runtime only:** include NVIDIA's `inference_graph.launch.py`, with absolute topics, and
   remap its `joint_commands` output into the robot namespace.

**Do it.** Create `src/go1_bringup/launch/go1_policy.launch.py`:

```python
"""Run a LEAPP policy on the Go1 with NVIDIA Isaac ROS Deploy.

Starts everything go1_low.launch.py starts, plus, depending on the policy's
``runtime`` in ``policies.yaml``:

  ros2_control  inference_controller + safety_controller (+ freeze_controller),
                loaded INACTIVE in the same controller_manager.
  nodes         forward_joint_command_controller + safety_controller (+ freeze),
                loaded INACTIVE, and NVIDIA's inference graph
                (InputBuilderNode -> TritonNode -> OutputBuilderNode).

Nothing moves until you run ``ros2 run go1_bringup policy start``.

Launch arguments:
    policy:              Name of an entry in policies.yaml (required).
    params_file:         Low-level parameters YAML (required, as for go1_low).
    bundle:              Optional: LEAPP YAML that overrides the entry's bundle.
    policy_params_file:  Default: params.policy.yaml next to params_file.
    policies_file:       Default: policies.yaml next to params_file.
    namespace:           Default ``go1``.
    use_mock_hardware:   ``true`` = no robot needed.

Example::

    ros2 launch go1_bringup go1_policy.launch.py policy:=offroad \\
        params_file:=/ros2_ws/config/params.low.yaml use_mock_hardware:=true
"""

import tempfile
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare

#: Controllers each runtime needs between the policy and the hardware.
RUNTIME_CONTROLLERS = {
    'ros2_control': ['safety_controller', 'inference_controller'],
    'nodes': ['safety_controller', 'forward_joint_command_controller'],
}


class NoAliasDumper(yaml.SafeDumper):
    """ROS parameter files must not contain YAML anchors (&id001)."""

    def ignore_aliases(self, data):
        return True


def deep_merge(base, override):
    """Merge dict ``override`` into dict ``base`` (nested), return base."""
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            deep_merge(base[key], value)
        else:
            base[key] = value
    return base


def resolve_topic(topic, namespace):
    """cmd_vel -> /go1/cmd_vel ; /camera/x stays /camera/x."""
    if topic.startswith('/') or not namespace:
        return topic
    return f'/{namespace}/{topic}'


def setup(context):
    """Resolve the policy entry and build all actions (needs real argument values)."""
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    params_file = Path(arg('params_file')).expanduser()
    config_dir = params_file.parent
    policy_params_file = Path(arg('policy_params_file') or config_dir / 'params.policy.yaml')
    policies_file = Path(arg('policies_file') or config_dir / 'policies.yaml')
    namespace = arg('namespace').strip('/')
    name = arg('policy')

    policies = yaml.safe_load(policies_file.read_text()) or {}
    if name not in policies:
        raise RuntimeError(f"Policy '{name}' not in {policies_file}. Options: {list(policies)}")
    entry = policies[name]
    runtime = entry.get('runtime')
    if runtime not in RUNTIME_CONTROLLERS:
        raise RuntimeError(f"Policy '{name}': runtime must be one of {list(RUNTIME_CONTROLLERS)}")

    bundle = Path(arg('bundle') or entry['bundle']).expanduser().resolve()
    if not bundle.is_file():
        raise RuntimeError(f'LEAPP bundle not found: {bundle}')
    source_to_topic = entry.get('source_to_topic') or {}

    # ---- 1. One extra parameter file: params.policy.yaml + per-policy values ----
    params = yaml.safe_load(policy_params_file.read_text()) or {}
    overrides = {}
    if runtime == 'ros2_control':
        inference = {
            'config_path': str(bundle),
            'decimation': int(entry.get('decimation', 10)),
        }
        if source_to_topic:
            # Relative names work here: the controller's node lives in <namespace>.
            inference['source_to_topic'] = source_to_topic
            # Force these sources to come from topics even if a state converter exists.
            inference['topic_input_sources'] = list(source_to_topic)
        overrides['/**/inference_controller'] = {'ros__parameters': inference}
    if entry.get('safety'):
        overrides['/**/safety_controller'] = {'ros__parameters': entry['safety']}
    deep_merge(params, overrides)

    merged = tempfile.NamedTemporaryFile(
        mode='w', prefix=f'go1_policy_{name}_', suffix='.yaml', delete=False)
    yaml.dump(params, merged, Dumper=NoAliasDumper, sort_keys=False)
    merged.close()

    actions = [
        # ---- 2. The normal low-level stack, with the extra file ----
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('go1_bringup'), 'launch', 'go1_low.launch.py']),
            launch_arguments={
                'params_file': str(params_file),
                'extra_params_file': merged.name,
                'namespace': namespace,
                'use_mock_hardware': arg('use_mock_hardware'),
            }.items(),
        ),
        # ---- 3. Load (not activate) the policy controllers ----
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[
                'freeze_controller', *RUNTIME_CONTROLLERS[runtime],
                '--controller-manager', 'controller_manager',
                '--param-file', str(params_file),
                '--param-file', merged.name,
                '--inactive',
            ],
            output='screen',
        ),
    ]

    # ---- 4. ROS 2 node runtime: NVIDIA's inference graph ----
    if runtime == 'nodes':
        mapping = ','.join(
            f'{src}:{resolve_topic(topic, namespace)}' for src, topic in source_to_topic.items())
        actions.append(GroupAction([
            # OutputBuilderNode publishes JointCommand on "joint_commands";
            # forward_joint_command_controller listens on /<namespace>/joint_commands.
            SetRemap(src='joint_commands', dst=resolve_topic('joint_commands', namespace)),
            IncludeLaunchDescription(
                PathJoinSubstitution([FindPackageShare('isaac_ros_deploy_bringup'), 'launch',
                                      'inference_graph.launch.py']),
                launch_arguments={
                    'config_path': str(bundle),
                    'source_to_topic': mapping,
                    'publish_rate': str(float(entry.get('publish_rate', 0.0))),
                }.items(),
            ),
        ]))
    return actions


def generate_launch_description():
    """Build the launch description."""
    return LaunchDescription([
        DeclareLaunchArgument('policy', description='Entry in policies.yaml'),
        DeclareLaunchArgument('params_file', description='Go1 low-level parameters YAML'),
        DeclareLaunchArgument('bundle', default_value='',
                              description='Override the LEAPP bundle YAML of the entry'),
        DeclareLaunchArgument('policy_params_file', default_value='',
                              description='Default: params.policy.yaml next to params_file'),
        DeclareLaunchArgument('policies_file', default_value='',
                              description='Default: policies.yaml next to params_file'),
        DeclareLaunchArgument('namespace', default_value='go1'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false'),
        OpaqueFunction(function=setup),
    ])
```

??? question "Check yourself: why is freeze_controller spawned before safety_controller?"
    The safety controller's OOD detector may request a switch to `freeze_controller` at any time
    once active. If `freeze_controller` were not loaded yet, the switch would fail. NVIDIA's G1
    launch has the same rule ("keeps safety_controller from running until freeze_controller
    already exists").

### Step 8 — The `policy` command, dependencies, install

**Goal.** Three commands an operator can trust: `policy start`, `policy blend <x>`, `policy stop`.

**Why.** The order matters, and doing it by hand under pressure invites mistakes:

- **start**: set `blend_ratio = 0` *first*, then in **one STRICT switch** deactivate
  `stand_controller` and activate `safety_controller` + `inference_controller`. One switch means the
  joints are never ownerless; STRICT means all or nothing.
- **blend**: only after the policy is active, i.e. after the first `cmd_vel`. The inference
  controller defers activation until every topic input has delivered one message. NVIDIA warns that
  enabling full authority before that "applies its first inference in one step".
- **stop**: blend back to 0, wait for the ramp, then hand back to `stand_controller`. If OOD fired,
  `freeze_controller` is active, and stop handles that too.

**Do it.** Create `src/go1_bringup/scripts/policy` (`chmod +x`):

```python
#!/usr/bin/env python3
"""Hand the Go1 to a LEAPP policy and take it back (go1_policy.launch.py must run).

    ros2 run go1_bringup stand up            # first: the robot must be standing
    ros2 run go1_bringup policy start        # policy chain takes over, blend_ratio = 0
    ros2 run go1_bringup policy blend 1.0    # ramp the policy in (after the first cmd_vel!)
    ros2 run go1_bringup policy stop         # blend to 0, then stand_controller holds the pose
    ros2 run go1_bringup policy status

Options: --namespace NS (default go1), --force (start even if not standing).
"""

import argparse
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.utilities import remove_ros_args

STAND = 'stand_controller'
SAFETY = 'safety_controller'
FREEZE = 'freeze_controller'
# The controller that feeds safety_controller: one per runtime (go1_policy.launch.py)
FEEDERS = ['inference_controller', 'forward_joint_command_controller']
STREAMING = ['position_controller', 'velocity_controller', 'effort_controller',
             'kp_controller', 'kd_controller']


class Go1Policy:
    """Thin client for the controller_manager and safety_controller services."""

    def __init__(self, node):
        self.node = node
        self.list_cli = node.create_client(ListControllers, 'controller_manager/list_controllers')
        self.switch_cli = node.create_client(
            SwitchController, 'controller_manager/switch_controller')
        self.set_cli = node.create_client(SetParameters, f'{SAFETY}/set_parameters')
        self.get_cli = node.create_client(GetParameters, f'{SAFETY}/get_parameters')

    def call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=5.0):
            self.node.get_logger().error(f'{client.srv_name} not available - is go1_policy running?')
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        return future.result()

    def states(self):
        """{controller name: 'active' | 'inactive' | ...}"""
        result = self.call(self.list_cli, ListControllers.Request())
        return {} if result is None else {c.name: c.state for c in result.controller}

    def switch(self, activate=(), deactivate=()):
        req = SwitchController.Request()
        req.activate_controllers = list(activate)
        req.deactivate_controllers = list(deactivate)
        # STRICT: either the whole switch happens or nothing does.
        req.strictness = SwitchController.Request.STRICT
        req.timeout.sec = 5
        result = self.call(self.switch_cli, req)
        ok = result is not None and result.ok
        if not ok:
            self.node.get_logger().error(
                f'switch failed: activate={list(activate)} deactivate={list(deactivate)}')
        return ok

    def set_blend(self, value):
        param = Parameter(name='blend_ratio', value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
        result = self.call(self.set_cli, SetParameters.Request(parameters=[param]))
        ok = result is not None and result.results and result.results[0].successful
        if not ok:
            self.node.get_logger().error(f'could not set {SAFETY} blend_ratio={value}')
        return ok

    def get_double(self, name, default):
        result = self.call(self.get_cli, GetParameters.Request(names=[name]))
        if result is None or not result.values:
            return default
        return result.values[0].double_value or default


def start(go1, states, force):
    feeder = next((f for f in FEEDERS if f in states), None)
    if feeder is None or SAFETY not in states:
        go1.node.get_logger().error('No policy controllers loaded. Launch go1_policy.launch.py.')
        return False
    if states.get(STAND) != 'active' and not force:
        go1.node.get_logger().error(
            'stand_controller is not active. Run `ros2 run go1_bringup stand up` first '
            '(or --force if the robot is hanging).')
        return False
    # blend_ratio = 0 BEFORE the chain activates: it starts by holding the current pose.
    if not go1.set_blend(0.0):
        return False
    to_stop = [c for c in [STAND, FREEZE, *STREAMING] if states.get(c) == 'active']
    if not go1.switch(activate=[SAFETY, feeder], deactivate=to_stop):
        return False
    go1.node.get_logger().info(
        f'{SAFETY} + {feeder} active, blend_ratio = 0 (holding the pose).\n'
        '  1. Publish a velocity command (the ros2_control policy waits for the first one).\n'
        '  2. ros2 run go1_bringup policy blend 1.0')
    return True


def stop(go1, states):
    active_chain = [c for c in [*FEEDERS, SAFETY, FREEZE] if states.get(c) == 'active']
    if SAFETY in active_chain:
        go1.set_blend(0.0)
        # Wait until blend_ratio has ramped down (it moves at max_blend_ratio_speed).
        speed = go1.get_double('max_blend_ratio_speed', 1.0)
        wait = 1.0 / speed + 0.5
        go1.node.get_logger().info(f'Blending back to the held pose for {wait:.1f} s ...')
        time.sleep(wait)
    to_stop = active_chain + [c for c in STREAMING if states.get(c) == 'active']
    if not go1.switch(activate=[STAND], deactivate=to_stop):
        return False
    go1.node.get_logger().info('stand_controller holds the pose. `stand down` to lie down.')
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('action', choices=['start', 'stop', 'blend', 'status'])
    parser.add_argument('value', nargs='?', type=float, help='blend ratio 0..1 (for blend)')
    parser.add_argument('--namespace', default='go1')
    parser.add_argument('--force', action='store_true')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('go1_policy_cli', namespace=args.namespace)
    go1 = Go1Policy(node)
    ok = False
    try:
        states = go1.states()
        if args.action == 'start':
            ok = start(go1, states, args.force)
        elif args.action == 'stop':
            ok = stop(go1, states)
        elif args.action == 'blend':
            if args.value is None or not 0.0 <= args.value <= 1.0:
                node.get_logger().error('blend needs a value between 0 and 1')
            else:
                ok = go1.set_blend(args.value)
        else:
            for name in [STAND, SAFETY, *FEEDERS, FREEZE]:
                if name in states:
                    print(f'{name:<36} {states[name]}')
            if SAFETY in states:
                print(f'blend_ratio = {go1.get_double("blend_ratio", 0.0)}')
            ok = True
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
```

Install it in `src/go1_bringup/CMakeLists.txt`:

```cmake
install(PROGRAMS scripts/stand scripts/policy DESTINATION lib/${PROJECT_NAME})
```

Add the dependencies to `src/go1_bringup/package.xml`, so `rosdep` installs them:

```xml
  <!-- policy mode (Isaac ROS Deploy, ROS 2 Lyrical) -->
  <exec_depend>isaac_ros_deploy_ros2_control</exec_depend>
  <exec_depend>isaac_ros_deploy_bringup</exec_depend>
  <exec_depend>rcl_interfaces</exec_depend>
```

Rebuild and source.

### Step 9 — First run, on mock hardware

**Goal.** Prove the wiring: the right interfaces are claimed, the right topics are subscribed, the
input vector has the right size and order, and the emergency switch reaches the controller manager.

**Why mock first.** Mock hardware echoes commands back as state and the IMU stays level, so the
robot's "dynamics" are nonsense. But every *connection* problem shows up here, at zero risk.

**Do it.**

```bash
ros2 launch go1_bringup go1_policy.launch.py policy:=offroad params_file:=$PWD/src/unitree_go1_ros/config/params.low.yaml use_mock_hardware:=true
```

Read the launch log. You want to see, from the inference controller:

```text
Found hardware input: joint_pos (kind: state/joint/position, ...)
Found hardware input: root_quat_w (kind: state/body/rotation, ...)
Found topic input: base_velocity (kind: command/body/velocity, source: command/body/velocity)
Found hardware output: joint_pos_target (kind: target/joint/position)
Subscribed to '/go1/cmd_vel' [geometry_msgs/msg/Twist] ...
Inference warmup complete.
```

Then, in other terminals:

```bash
ros2 run go1_bringup stand up
```

```bash
ros2 run go1_bringup policy start
```

```bash
ros2 topic pub -r 10 /go1/cmd_vel geometry_msgs/msg/Twist "{}"
```

```bash
ros2 run go1_bringup policy status
```

**Check, part 1: interfaces.**

```bash
ros2 control list_controllers -c /go1/controller_manager -v
```

`inference_controller` claims `safety_controller/<joint>/position_raw`, `…/kp_raw`, `…/kd_raw`;
`safety_controller` claims the 60 hardware command interfaces.

**Check, part 2: the observation vector.** Set `publish_debug_topics: true` in
`params.policy.yaml` (or in the `offroad` entry), relaunch, and:

```bash
ros2 topic echo /go1/inference_controller/debug_observation --once
```

This topic shows the **raw** tensors as the converters deliver them, before the core reorders
them or stacks history; feedback inputs are not included. Robot-state inputs come first, topic
inputs after. For the offroad bundle: 12 joint positions and 12 velocities (already in the bundle's
joint order, because the controller reads the interfaces by the bundle's names), 4 quaternion
values in `x, y, z, w` order, 3 angular velocities, and all **6** Twist values. 37 numbers in all.
Also set `debug_action_output_name` to your action output's name (for example
`joint_pos_target`); its default, `arm_action`, comes from another robot.

**Check, part 3: the emergency path.** Temporarily set `max_velocity: 0.01` in
`params.policy.yaml`, relaunch, `stand up`, `policy start`, and wiggle the robot (on mock, run
`policy blend 1.0`; the echoed targets will move the joints). The log must show the OOD trigger and
`ros2 run go1_bringup policy status` must show `freeze_controller active`. **If it does not, the
remap from Step 6 did not reach the controller nodes.** In that case run the policy stack with
`namespace:=` (empty) and report it, but do not go to the real robot without a working emergency
path. Restore the threshold afterwards.

??? question "Check yourself: debug_observation shows 37 numbers but the velocity-command part is all zeros. Why?"
    Either nothing publishes on `/go1/cmd_vel` yet (the core is not even active then: look for
    "Waiting for topic messages before activating core controller"), or you publish on another
    topic. A third cause: the Twist converter's names (`lin_vel_x`, …) do not match the bundle's
    names, so no reorder op picks the 3 of 6 values. Step 2's tool shows this.

### Step 10 — Prove the numbers, not just the wiring

**Goal.** Confidence that the policy sees on the robot what it saw in simulation.

**Why.** Wiring can be right while a sign, unit or order is wrong. Those bugs look like "the policy
does not transfer".

**Do it**, with the robot **hanging**, real hardware, chain active at `blend_ratio = 0`:

1. **Joint order.** Watch `debug_observation` and move one leg by hand, for example the front-right
   calf. Exactly one joint-position entry must change: the one at the index of `FR_calf_joint` in
   the bundle's `element_names` (Isaac Lab order, not this repo's order).
2. **IMU.** Tilt the robot nose down. The quaternion entries (shown here as `x, y, z, w`) must
   change the way `root_quat_w` changes in Isaac Lab for the same tilt. Turn the robot in place:
   the angular-velocity z entry must be positive when turning counter-clockwise seen from above,
   as in Isaac Lab.
3. **Command.** Publish `linear.x: 0.5`: the first of the 6 Twist entries must read 0.5. Then
   check, in `~/debug_action`, that the policy's output reacts to it.
4. **Offline replay** (strongest test). Your offroad export writes `reference.csv`: sensor values
   with the correct network outputs. Feed recorded inputs through the bundle and compare. The
   numbers must match to float precision.

### Step 11 — On the real robot

**Goal.** The policy walks the Go1, and you can take it back at any moment.

**Do it**, in this order, with someone holding the remote:

1. Robot hanging, feet just touching. Low-level mode on the robot (remote: L2+A, L2+B, L1+L2+START).
2. `ros2 launch go1_bringup go1_policy.launch.py policy:=offroad params_file:=…` (no mock).
3. `stand up`, then `policy start`. The robot holds its pose.
4. Start a **continuous** zero command: `ros2 topic pub -r 10 /go1/cmd_vel geometry_msgs/msg/Twist "{}"`.
5. `policy blend 0.3`. Watch. `policy blend 1.0`. The robot should hold a stable stance.
6. Lower it to the floor, rope slack but ready. Repeat 3–5. Then steer with small commands
   (`ros2 run go1_tools keyboard_teleop` publishes on `cmd_vel`), within the trained ranges.
7. `policy stop`, then `stand down`.

**Tune the OOD thresholds from data.** Record a good run:

```bash
ros2 bag record /go1/joint_states
```

Find the largest single-joint |velocity| and the largest mean over the 12 joints during normal
walking, and set `max_velocity` / `mean_velocity` about 1.5× above them.

**If the hardware trips `PowerProtect`**, the log says so and the legs go to damping. Your
`power_protect_level` is 1 (the lowest of 10, in `ros2_control.xacro`). Raise it one step at a
time.

??? question "Check yourself: the keyboard teleop stops publishing for 2 s while you think. What does the policy do, and could you change that?"
    With `topic_input_timeout_ms: 0` the inference controller keeps using the last command, so the
    robot keeps walking at the last speed. With a timeout (say 500 ms), a stale input makes the
    controller invalidate its outputs (NaN), and the safety controller holds the measured pose.
    Holding a pose mid-stride is not graceful either. A cleaner pattern is a command source that
    publishes zero when idle, such as a joystick node at a fixed rate.

---

## Part 2 — Heavy policies as ROS 2 nodes

### Step 12 — The node runtime, end to end

**Goal.** A multi-model or camera policy runs on the GPU in NVIDIA's inference graph, and its
joint commands go through the same safety controller.

**Why this shape.** Nothing in the 500 Hz loop waits for the GPU. The
`forward_joint_command_controller` copies the *latest* `JointCommand` into the safety controller's
`*_raw` interfaces every tick. The heavy graph publishes at its own rate (`publish_rate`, default:
the bundle's frequency).

**Do it.**

1. Check the bundle: `leapp_bundle check` must say *needs the ROS 2 node runtime* (or is fine with
   it), and every input must show `node runtime: ROS topic`, `feedback`, or a raw TensorList (Step 13).
2. Add an entry like `depth_walker` in `policies.yaml` with `runtime: nodes`. Map every input
   source to a topic: joints and IMU come from `/go1/joint_states` and
   `/go1/imu_sensor_broadcaster/imu`, which the broadcasters already publish.
3. Launch with `policy:=depth_walker`. The same `stand up` → `policy start` → `policy blend`
   sequence works: `policy` finds `forward_joint_command_controller` instead of
   `inference_controller`.

**Check.**

```bash
ros2 topic hz /go1/joint_commands
```

```bash
ros2 topic echo /go1/joint_commands --once
```

The rate must be the bundle's frequency. `names` must contain the 12 Go1 joint names: the forwarder
maps commands by name, so the order does not matter, but the names do.

!!! warning "The forwarder holds the last command"
    If the inference graph crashes, `forward_joint_command_controller` keeps sending the last
    `JointCommand` (a frozen position target, not a free fall). Watch `ros2 topic hz` during tests,
    and keep the OOD detector configured.

??? question "Check yourself: why does the node runtime read joints from /go1/joint_states, which is published by a controller, instead of from state interfaces?"
    Only code inside the controller manager can read state interfaces. The node runtime is a
    separate process, so it must use topics. joint_state_broadcaster publishes them every tick, so
    the extra delay is about one message hop, which a 10–50 Hz vision policy tolerates.

### Step 13 — Camera and depth inputs

**Goal.** Feed images into a node-runtime policy.

**RGB.** If the bundle input has `kind: state/camera/image`, the built-in converter takes a
`sensor_msgs/Image` in `rgb8` or `bgr8` and produces `[1, H, W, C]` float32. Map it with
`source_to_topic`. The camera must publish at the size the policy expects: the converter does not
resize.

**Depth.** There is no depth converter in release 5.1. There are two ways in:

1. **No-kind passthrough (no NVIDIA code changes).** An input **without a `kind`** is read from an
   `isaac_ros_tensor_msgs/TensorList` topic: the runtime takes the tensor whose name equals the
   input name (`input_builder_node.cpp`). A small node of yours makes that tensor. If Isaac Lab
   exported the depth input with a kind the runtime does not know, delete that `kind:` line in the
   bundle YAML (keep a copy of the original).
2. **A real converter.** Copy NVIDIA's `ImageConverter` in `message_to_tensor_converters.cpp`, add
   `32FC1`/`16UC1` handling, register it under your kind in `initialize_input_converters()`, and
   build `isaac_ros_deploy` from source. Registration happens at compile time, so this means
   maintaining a patched copy. Use it when a depth policy becomes permanent.

Start with option 1. Create `src/go1_tools/scripts/depth_to_tensor`:

```python
#!/usr/bin/env python3
"""Turn a depth image into the tensor a LEAPP bundle input expects.

Isaac ROS Deploy's image converter only takes rgb8/bgr8. A bundle input with
NO kind is read by the ROS 2 node runtime from a TensorList topic instead:
the tensor whose name equals the input's name is used. This node makes that
tensor from a depth camera.

    ros2 run go1_tools depth_to_tensor --ros-args \\
        -p input_name:=depth -p height:=58 -p width:=87 -p max_range:=3.0 \\
        -r image:=/camera/depth/image_rect_raw -r tensor:=/camera/depth_tensor

Do here ONLY what the simulator did not do (resize, units, invalid pixels).
Clipping/normalising that happened in an Isaac Lab observation term is already
inside the exported ONNX graph; doing it twice is a classic sim-to-real bug.
"""

import numpy as np
import rclpy
from isaac_ros_tensor_msgs.msg import TensorList
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from tensor_msgs.msg import ExperimentalTensor

DLPACK_FLOAT = 2  # DLPack type code for IEEE floats (kDLFloat)


class DepthToTensor(Node):
    def __init__(self):
        super().__init__('depth_to_tensor')
        self.name = self.declare_parameter('input_name', 'depth').value
        self.h = self.declare_parameter('height', 58).value
        self.w = self.declare_parameter('width', 87).value
        self.max_range = self.declare_parameter('max_range', 3.0).value
        self.pub = self.create_publisher(TensorList, 'tensor', 1)
        self.create_subscription(Image, 'image', self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        if msg.encoding == '16UC1':  # RealSense: millimetres
            depth = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width) / 1000.0
        elif msg.encoding == '32FC1':  # metres
            depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        else:
            self.get_logger().error(f'unsupported encoding {msg.encoding}', once=True)
            return
        depth = np.nan_to_num(depth.astype(np.float32), nan=self.max_range)
        depth[depth <= 0.0] = self.max_range  # 0 = "no return" on most cameras
        # Nearest-neighbour resize with numpy only (no OpenCV dependency).
        rows = np.linspace(0, msg.height - 1, self.h).astype(int)
        cols = np.linspace(0, msg.width - 1, self.w).astype(int)
        depth = depth[rows][:, cols]

        tensor = ExperimentalTensor()
        tensor.shape = [1, 1, self.h, self.w]  # MUST equal the bundle input's shape
        tensor.strides = []                    # empty = contiguous row-major
        tensor.dtype_code = DLPACK_FLOAT
        tensor.dtype_bits = 32
        tensor.dtype_lanes = 1
        tensor.byte_offset = 0
        tensor.data = np.ascontiguousarray(depth, np.float32).tobytes()

        out = TensorList()
        out.header = msg.header
        out.names = [self.name]
        out.tensors = [tensor]
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(DepthToTensor())


if __name__ == '__main__':
    main()
```

Install it like `leapp_bundle`, and add `<exec_depend>python3-numpy</exec_depend>`,
`<exec_depend>sensor_msgs</exec_depend>` and `<exec_depend>isaac_ros_tensor_msgs</exec_depend>` to
`go1_tools/package.xml`.

!!! note "Check the message fields once"
    The fields above are the ones NVIDIA's own `torch_to_tensor_msg()` fills. Confirm them on your
    install with `ros2 interface show tensor_msgs/msg/ExperimentalTensor` before relying on the node.

**Check.** `ros2 topic echo /camera/depth_tensor --once --no-arr` shows one tensor named like the
input, with the bundle's shape. In the launch log, the input builder subscribes to it.

??? question "Check yourself: the simulated depth camera clipped at 3 m and normalised to [0, 1]. Where does that go?"
    Probably nowhere in your node. If clipping and normalising happened inside an Isaac Lab
    observation term, LEAPP traced them into the ONNX. Your node must deliver what the *sensor
    term* delivered in simulation (metres, at the simulated resolution), and nothing more. Read the
    bundle's graph PNG to see where the input enters.

### Step 14 — The hybrid: heavy brain, light legs

**Goal.** A vision policy decides *where to go*, and your proprioceptive locomotion policy decides
*how to move the legs*.

```text
camera ─▶ [vision policy, node runtime, 5–10 Hz] ─Twist─▶ /go1/cmd_vel
                                                              │
                       [offroad policy, ros2_control, 50 Hz] ◀┘ ─▶ safety_controller ─▶ motors
```

**Why.** It is the best of both: the leg policy keeps hard real-time timing and its tested
behaviour; the heavy network can be slow, run on the GPU, or crash, and the legs still get
commands. NVIDIA's G1 GR00T example combines the two runtimes in the same way.

**Do it.** Launch `policy:=offroad` as in Part 1. Then start the vision graph separately, routing
its velocity output into the leg policy's command topic:

```bash
ros2 launch isaac_ros_deploy_bringup inference_graph.launch.py config_path:=$HOME/policies/vision/vision.yaml namespace:=vision source_to_topic:=state/camera/image:/camera/color/image_raw output_to_topic:=<output_name>:/go1/cmd_vel
```

`<output_name>` is the bundle output with `kind: velocity_command` (the converter writes a
`geometry_msgs/Twist`). Do not run a teleop on `/go1/cmd_vel` at the same time.

---

## Part 3 — Reference

### Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Failed to claim state interface imu/orientation.x` | Step 3 not done, or old URDF cached: rebuild `go1_description` |
| "No converter found for kind 'joint/position'" / inputs are zeros | new-style bundle: `leapp_bundle convert` (Step 2) |
| "ros2_control InferenceController only supports single-model graphs" | multi-model bundle: use `runtime: nodes` |
| "Waiting for topic messages before activating core controller" | nothing on the mapped topic (`/go1/cmd_vel`): publish once |
| robot kicks one leg on `blend` | joint-order or name mismatch: Step 10.1 |
| OOD fires but nothing switches | switch service remap (Step 6) not effective: Step 9 part 3 |
| chain deactivates near joint limits (Lyrical) | `enforce_command_limits: false` missing in the controller_manager params |
| `PowerProtect tripped` | raise `power_protect_level` one step |
| everything is fine on mock, robot stumbles | gains or rate differ from training: compare kp/kd and `decimation` with the bundle |

### Checklist before every first real run of a new policy

- [ ] `isaaclab leapp deploy` walks in simulation with this exact bundle.
- [ ] `leapp_bundle check`: every input connected, names match, frequency and gains noted.
- [ ] `decimation` × policy rate = `update_rate`.
- [ ] Mock run: controllers claim the right interfaces, the debug vector has the right length.
- [ ] Emergency path proven (Step 9, part 3).
- [ ] Hanging test: joint order, IMU and command entries checked (Step 10).
- [ ] Remote in hand, area clear, `blend_ratio` raised only after the first command.

### What is still unverified

- **Running on NVIDIA's controllers.** Your `unitree-go1-offroad-ppo` session was installing
  NVIDIA's runtime to test the offroad bundle with simulated motors. Its result should confirm or
  correct Steps 3–9.
- **The switch-service remap** (Step 6) relies on ros2_control passing the process's remap rules
  to controller nodes. Step 9 part 3 tests it; the fallback is an empty namespace.
- **Your bundle's annotation style.** It depends on the leapp version used for the export. Step 2
  tells you.
- **Exact apt package names** on the Isaac ROS buildfarm.

### Glossary

| Term | Meaning |
|---|---|
| LEAPP | NVIDIA's exporter: traces a policy with its pre/post-processing into a bundle |
| bundle | YAML contract + ONNX + initial values |
| kind | semantic type of a tensor, picks the converter |
| element_names | per-dimension names, define the order the network wants |
| converter | turns a ROS message or ros2_control interface into a tensor, or back |
| chaining | a controller writing another controller's reference interfaces |
| `*_raw` | the safety controller's input interfaces |
| blend_ratio | 0 = hold pose, 1 = policy command |
| OOD | out of domain: a state the policy never saw (here: joint speed limits) |
| decimation | run the policy every N control ticks |

### Sources

- Isaac ROS Deploy docs: overview, concepts (how it works, both runtimes, converters, safety),
  how-to guides (bring your own policy / embodiment, custom converters), reference (converter
  catalog and interfaces), AGILE tutorial.
- Source of `NVIDIA-ISAAC-ROS/isaac_ros_deploy` (release 5.1): `inference_controller.cpp`,
  `safety_controller.cpp`, `state_interface_converters.cpp`, `command_interface_converters.cpp`,
  `message_to_tensor_converters.cpp`, `input_term.cpp`, `input_builder_node.cpp`,
  `inference_graph.launch.py`.
- `NVIDIA-ISAAC-ROS/isaac_ros_robots`: G1 `controller_manager.yaml`, `controller_groups.yaml`,
  `unitree_g1_controller_manager.launch.py`, `unitree_g1_inference_graph.launch.py`.
- `nvidia-isaac/leapp` docs (kinds and axes, legacy semantics, generated configs) and Isaac Lab's
  LEAPP exporter (`export_annotator.py`, `exporting_policies_with_leapp.rst`).
