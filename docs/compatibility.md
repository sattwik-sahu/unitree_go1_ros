# Compatibility

Everything runs in Docker, so the host only needs Docker. The ROS 2 distro and Ubuntu version
are fixed inside the image.

## Modes

| | High-level | Low-level | Policy (Isaac ROS Deploy) |
|---|---|---|---|
| **Compose profile** | `high` | `low` | `policy` |
| **ROS 2 in the image** | Jazzy | Jazzy | Lyrical |
| **Ubuntu in the image** | 24.04 Noble | 24.04 Noble | 24.04 Noble |
| **Host OS** | Linux | Linux | Linux |
| **CPU** | x86_64 ✅ · arm64 ⚠️ | x86_64 ✅ · arm64 ⚠️ | x86_64 ✅ · Jetson Thor ⚠️ |
| **GPU** | not needed | not needed | NVIDIA Ampere or newer, driver ≥ 595 |
| **Link to the Go1** | Wi-Fi or Ethernet | Ethernet | Ethernet |
| **Runs on the Go1's Jetson Nano** | ❌ | ❌ | ❌ |
| **Tested in CI** | ✅ build, tests, mock start | ✅ build, tests, mock start | ❌ image too large |
| **Simulation** (`sim` profile) | ✅ | ✅ | ✅ |

✅ supported and tested · ⚠️ should work but is untested · ❌ not supported

!!! note "Notes"
    - **Host OS:** compose uses `network_mode: host`, which needs a Linux host. On macOS and
      Windows, Docker Desktop's host networking does not reach the robot's UDP ports reliably.
    - **arm64:** `go1_driver` links the Unitree SDK's arm64 library on arm64, but CI only builds x86_64.
    - **Jetson Thor:** build the policy image with `ISAAC_ROS_SUITE=noble-jetpack`
      (see [Isaac ROS Deploy](isaac-deploy.md#requirements)).
    - **Other ROS 2 distros:** the image takes a `ROS_DISTRO` build arg, but only Jazzy is tested.
      Humble (Ubuntu 22.04) and Rolling are not supported.

## Simulation

| | Requirement |
|---|---|
| **Image** | `nvcr.io/nvidia/isaac-sim:6.2.0` (Ubuntu 24.04) |
| **GPU** | NVIDIA RTX GPU (tested on an RTX A4500); Newton physics runs on `cuda:0` |
| **Disk** | about 21 GB for the image, plus the shader cache volume |

See [Test in simulation](simulation.md).
