# Teleop & Foxglove

Developer tools from `go1_tools`. Installed in the devcontainer, **not** in the robot image.

## Keyboard teleop

```bash
ros2 run go1_tools keyboard_teleop
```

```
   u    i    o       i / ,   forward / back
   j    k    l       j / l   turn
   m    ,    .       J / L   strafe (shift)
                     k / space  stop
```

Hold a key to move, release to stop. Publishes to `/go1/cmd_vel` at 20 Hz while held.

!!! note "Use `ros2 run`, not `ros2 launch`"
    Launch does not pass the keyboard to its processes.

Options: `--ros-args -p speed:=0.2 -p turn:=0.5 -r __ns:=/other_ns`

## Foxglove

```bash
ros2 launch go1_tools foxglove.launch.py
```

Open [Foxglove](https://app.foxglove.dev) → **Open connection** → `ws://localhost:8765`.

Then **Layout → Import from file** → `src/go1_tools/foxglove/go1_layout.json`.
It has a 3D view with the robot model (from `/go1/robot_description`) and an IMU plot.

!!! note "Meshes"
    The bridge serves the meshes (`package://go1_description/...`), so launch it from a shell
    with the workspace sourced. The body mesh is 64 MB: give it a few seconds the first time.

!!! warning "Local only by default"
    The bridge listens on `127.0.0.1`. With host networking, `address:=0.0.0.0` exposes
    **all** topics, including `cmd_vel`, to your whole network.
