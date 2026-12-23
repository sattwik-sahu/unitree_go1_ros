# Troubleshooting

??? question "`No state received from the robot yet` (high-level)"
    - `ping 192.168.123.161` works?
    - Your IP is `192.168.123.x`? See [Setup → Network](setup.md#2-network).

??? question "`No LowState from 192.168.123.10` (low-level)"
    - The robot is in low-level mode? See [Low-level → step 1](low-level.md#1-put-the-robot-in-low-level-mode).
    - `ping 192.168.123.10` works?

??? question "Foreign robot frames / meshes in Foxglove or RViz"
    Another ROS 2 system on your network uses the same domain. Pick your own:
    `export ROS_DOMAIN_ID=42` on the host (devcontainer) or in `.env` (compose). All your
    machines need the same value.

??? question "Robot model missing in Foxglove"
    - Use the shipped layout (see [Foxglove](tools.md#foxglove)): our URDF is on `/go1/robot_description`, not `/robot_description`.
    - Launch the bridge with the workspace sourced, so it can resolve `package://` meshes.

??? question "Params are ignored"
    The YAML key must match the node: use `/**/go1_high_level:` (any namespace).
    Check: `ros2 param get /go1/go1_high_level max_vx`.

??? question "Topics visible, but no data between containers"
    - Same `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` everywhere?
    - Zenoh: is a router running? (`docker compose --profile zenoh up`)
    - Keep `FASTDDS_BUILTIN_TRANSPORTS` on `UDPv4` (already set in compose and the devcontainer).
      Fast DDS shared memory fails between containers running as different users.

??? question "Red squiggles in the editor"
    ```bash
    colcon build
    ln -sf ../../build/go1_driver/compile_commands.json src/go1_driver/
    ```
    Then *clangd: Restart language server*.

??? question "Meshes are tiny text files / robot model missing"
    ```bash
    git lfs install && git lfs pull
    ```

??? question "`Could not enable FIFO RT scheduling`"
    Harmless in the devcontainer. The compose `low` profile grants real-time priority.
