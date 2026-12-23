# Cameras

The Go1 has five built-in stereo cameras. This driver can publish them as ROS 2 images.
They are **off by default**.

| Camera | Looks | Frame |
|---|---|---|
| `face` | forward | `camera_optical_face` |
| `chin` | down, from under the head | `camera_optical_chin` |
| `left` | to the left | `camera_optical_left` |
| `right` | to the right | `camera_optical_right` |
| `belly` | down, from under the body | `camera_optical_rearDown` |

!!! info "Two kinds of computer"
    - **Your computer**: the one that runs this repo. A workstation in the lab, or a board on the
      robot's back such as a Jetson Orin Nano Super.
    - **Internal computers**: three small computers *inside* the robot. The cameras are plugged into
      them, not into your computer. You never have to log in to them.

## 1. Set up the robot (once per robot)

You need a working [setup](setup.md), with your computer connected to the robot **by cable**.
Turn the robot on, wait two minutes, then:

```bash
docker compose run --rm camera_setup
```

1. **Install** puts a small helper program on the internal computers. Leave the password empty
   unless somebody changed it.
2. **Test** shows the frame rate of each camera and saves a picture of each in `camera_check/`.
   Two pictures mixed up? Select one of them in the table, press `s` and test again.
3. Turn cameras on or off with `enter`. Your choice is saved in `.env` as `GO1_CAMERAS`.

Moving from the workstation to the board on the robot? Nothing to repeat on the robot: the helper
sends the video to whichever computer asks. Only set `GO1_CAMERAS` there.

## 2. Use them

Start the driver as always. The cameras you chose start with it:

```bash
docker compose --profile low up    # or high, or policy
```

Or choose for one run only:

```bash
GO1_CAMERAS=face,chin docker compose --profile low up
```

`GO1_CAMERAS=all` starts all five; empty means off.

| Topic (under `/go1`) | Type |
|---|---|
| `camera/<name>/<eye>/image_raw` | `sensor_msgs/Image`, `bgr8` |
| `camera/<name>/<eye>/image_raw/compressed` | `sensor_msgs/CompressedImage`, JPEG |

`<eye>` is `left` or `right`. Only `left` is on by default. Use the compressed topic over Wi-Fi and
in Foxglove.

```bash
ros2 topic hz /go1/camera/face/left/image_raw
```

Without Docker: `ros2 launch go1_cameras cameras.launch.py cameras:=face,chin`.

!!! warning "Obstacle avoidance"
    Each camera can be read by one program only. When you use a camera, the helper stops the Unitree
    program that reads it, so Unitree's own obstacle avoidance no longer sees through that camera
    **until the robot restarts**. Cameras you don't use are left alone.

## Settings

In `config/params.cameras.yaml`: which eyes, resolution, frame rate and video quality.

- **Stereo:** set `eyes: ["left", "right"]`. Both eyes come from the same picture and have the same
  time stamp.
- **Time stamps** are taken when a picture arrives at your computer. If you have measured the delay,
  put it in `latency`.
- **No calibration:** the pictures are the raw fisheye view and there is no `camera_info` topic.

## How it works

```text
internal computer                                    your computer
camera ─▶ helper (go1-cameras.service) ─ H.264/UDP ─▶ go1_cameras node ─▶ ROS 2 topics
                    ◀──── "send me face", every second ────
```

The helper does nothing until the node asks for a camera, and stops 5 seconds after the last
request. It needs only what the internal computers already have, so nothing is compiled there.
`u` in the setup screen takes it off again.

Anyone on the robot's network can ask for the video, so keep the robot off networks you don't trust.

## Try it without a robot

The helper can send test pictures instead. In the [devcontainer](setup.md#3-devcontainer):

```bash
sudo apt-get install -y gstreamer1.0-tools gstreamer1.0-plugins-ugly
ros2 run go1_cameras go1_camera_agent.py --fake face
```

```bash
ros2 run go1_cameras camera_node --ros-args -r __ns:=/go1 -p cameras:=[face] -p face.host:=127.0.0.1
```

## Problems

In the setup screen:

| Status | What to do |
|---|---|
| `offline` | Robot on for two minutes? Cable in? Can you `ping 192.168.123.13`? |
| `not installed` | Press **Install** |
| `no picture` | Read the line below the table: it names the reason. Restart the robot and test again. If `/dev/video...` does not exist, the camera itself is not detected: check its cable |

When running, the driver's log says what is wrong with each camera (`docker compose logs go1_cameras`).

??? question "`no answer from the robot's internal computer`"
    - Is the helper installed? `docker compose run --rm camera_setup`
    - Can you reach it? `ping 192.168.123.13` (face, chin), `.14` (left, right), `.15` (belly)
    - The robot needs about two minutes after power-on.

??? question "`the robot is sending, but no picture arrives`"
    A firewall on your computer blocks the video. Allow UDP ports 9201-9205 from `192.168.123.0/24`.

??? question "`already streaming to ...`"
    Another computer is using this camera. Stop the driver there first.

??? question "Raw images arrive in jerks"
    Allow bigger network buffers on your computer (outside Docker), then restart the driver:

    ```bash
    echo "net.core.rmem_max=4194304" | sudo tee /etc/sysctl.d/60-go1-cameras.conf
    sudo sysctl --system
    ```

    Still slow? Use the compressed topic, or `resolution: half`.

## Credits

The idea of a camera service on the internal computers, and which camera is plugged in where, come
from [komatachi-robotics/go1](https://github.com/komatachi-robotics/go1) (MIT). The video format
follows Unitree's [UnitreecameraSDK](https://github.com/unitreerobotics/UnitreecameraSDK).
