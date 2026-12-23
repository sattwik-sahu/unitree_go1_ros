# Deploy on the robot

`compose.yaml` in the repo root, two profiles. Pick exactly one:

```bash
docker compose --profile high up   # high-level
docker compose --profile low up    # low-level
```

Ctrl-C (or `docker compose down`) sends SIGINT: nodes shut down cleanly.

## Configure

Set these in your shell or in a `.env` file (`cp .env.example .env`):

| Variable | Default | |
|---|---|---|
| `GO1_NAMESPACE` | `go1` | namespace for all nodes/topics |
| `GO1_HIGH_PARAMS` | `config/params.high.yaml` | high-level params file |
| `GO1_LOW_PARAMS` | `config/params.low.yaml` | low-level params file |
| `GO1_ROBOT_IP` | from the params file | robot address; `127.0.0.1` for the [simulator](simulation.md) |
| `GO1_CAMERAS` | empty (off) | [built-in cameras](cameras.md) to publish, e.g. `face,chin` |
| `ROS_DOMAIN_ID` | `0` | pick a unique one on shared networks |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | middleware, see below |

```bash
GO1_HIGH_PARAMS=./config/outdoor.yaml docker compose --profile high up
```

!!! note
    Params files are **mounted**: edit and restart, no rebuild. Code changes need
    `docker compose --profile high build`.

## Middleware (DDS / Zenoh)

Fast DDS, Cyclone DDS and Zenoh are all in the image. All ROS 2 processes that talk to each other must use the **same** one.

=== "Fast DDS (default)"

    Nothing to do.

=== "Cyclone DDS"

    ```bash
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp docker compose --profile high up
    ```

=== "Zenoh"

    ```bash
    RMW_IMPLEMENTATION=rmw_zenoh_cpp docker compose --profile high --profile zenoh up
    ```
    The `zenoh` profile starts the router (`rmw_zenohd`). One per machine.

Devcontainer: export `RMW_IMPLEMENTATION` / `ROS_DOMAIN_ID` on the host before opening it.

## Use it in a bigger system

```yaml
# compose.yaml
include:
  - path: unitree_go1_ros/compose.yaml
  # - path: navigation/compose.yaml
```

```bash
COMPOSE_PROFILES=high docker compose up
```
