# Setup

## 1. Clone

```bash
git clone --recursive https://github.com/sattwik-sahu/unitree_go1_ros.git
cd unitree_go1_ros
git lfs pull
```

!!! warning "Both flags matter"
    `--recursive` fetches the Unitree SDK submodule. `git lfs pull` fetches the robot meshes.
    Without them the build fails or the 3D model is missing.

## 2. Network

Give the computer's Ethernet port a static IP on the robot's network:

```bash
sudo nmcli con add type ethernet ifname <eth-iface> con-name go1 \
  ipv4.method manual ipv4.addresses 192.168.123.162/24
ping 192.168.123.161   # high-level controller
```

Other IP (e.g. Wi-Fi)? Set `robot_ip` in `config/params.high.yaml` / `config/params.low.yaml`.

## 3. Devcontainer

Open the repo with [DevPod](https://devpod.sh) (works with VS Code, Codium or the browser):

```bash
devpod up . --ide openvscode
```

Shared network with other ROS 2 users? Pick your own domain first, on the host:
`export ROS_DOMAIN_ID=42`.

Inside the container:

```bash
colcon build && source install/setup.bash
```

!!! note
    Changed `devcontainer.json` or the Dockerfile? Recreate: `devpod up . --recreate --ide openvscode`.
    Your code is mounted, so nothing is lost.
