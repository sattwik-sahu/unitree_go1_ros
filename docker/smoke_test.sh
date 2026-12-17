#!/usr/bin/env bash
# Start low and high level on mock hardware in the robot image and check that
# the robot stands up and that cmd_vel moves the odometry. Used by CI.
#   docker/smoke_test.sh [image]      (default: go1_control:deploy)
set -euo pipefail
image=${1:-go1_control:deploy}

run() {  # run <name> <script>: one container per level, isolated DDS domain
  docker run --rm --name "go1_smoke_$1" -e ROS_DOMAIN_ID=$((RANDOM % 100)) \
    -v "$PWD/config:/ros2_ws/config:ro" "$image" bash -c "$2"
}

echo "== low level: stand up and down"
run low '
  ros2 launch go1_bringup go1_low.launch.py params_file:=/ros2_ws/config/params.low.yaml \
      use_mock_hardware:=true > /tmp/launch.log 2>&1 &
  # the spawners need a few seconds to load the controllers
  for i in $(seq 30); do ros2 run go1_bringup stand up --duration 1.0 && break; sleep 2; done
  python3 - <<PY
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init()
node = Node("smoke")
msg = []
node.create_subscription(JointState, "/go1/joint_states", msg.append, 10)
while not msg:
    rclpy.spin_once(node, timeout_sec=1.0)
thighs = [p for n, p in zip(msg[-1].name, msg[-1].position) if n.endswith("thigh_joint")]
assert all(abs(p - 0.9) < 0.05 for p in thighs), thighs
print("stand pose reached:", thighs)
PY
  timeout 60 ros2 run go1_bringup stand down --duration 1.0
'

echo "== high level: cmd_vel moves the odometry"
run high '
  ros2 launch go1_bringup go1_high.launch.py params_file:=/ros2_ws/config/params.high.yaml \
      use_mock_hardware:=true > /tmp/launch.log 2>&1 &
  until ros2 topic list | grep -q /go1/odom; do sleep 0.5; done
  timeout 6 ros2 topic pub -r 20 /go1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}" > /dev/null &
  sleep 5
  x=$(timeout 10 ros2 topic echo --once --field pose.pose.position.x /go1/odom | grep -v WARNING | head -1)
  echo "odom x after driving: $x"
  python3 -c "assert float(\"$x\") > 0.5, \"robot did not move\""
'
echo "smoke test passed"
