# Deploy on the robot

One compose file, two profiles. Pick exactly one:

```bash
docker compose -f docker/compose.go1.yaml --profile high up   # high-level
docker compose -f docker/compose.go1.yaml --profile low up    # low-level
```

Ctrl-C (or `docker compose down`) sends SIGINT: nodes shut down cleanly.

## Configure

| Variable | Default | |
|---|---|---|
| `GO1_NAMESPACE` | `go1` | namespace for all nodes/topics |
| `GO1_HIGH_PARAMS` | `config/params.high.yaml` | high-level params file |
| `GO1_LOW_PARAMS` | `config/params.low.yaml` | low-level params file |
| `ROS_DOMAIN_ID` | `0` | |

```bash
GO1_HIGH_PARAMS=../config/outdoor.yaml docker compose -f docker/compose.go1.yaml --profile high up
```

!!! note
    Params files are **mounted**: edit and restart, no rebuild. Code changes need
    `docker compose -f docker/compose.go1.yaml --profile high build`.

## Use it in a bigger system

```yaml
# compose.yaml
include:
  - path: unitree_go1_ros/docker/compose.go1.yaml
  # - path: navigation/compose.yaml
```

```bash
COMPOSE_PROFILES=high docker compose up
```
